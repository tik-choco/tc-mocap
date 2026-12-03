//! Owner-only atomic files for local identities and approvals.
use crate::Error;
use std::{
    fs::{File, Metadata, OpenOptions},
    io::Write,
    path::Path,
};

pub(crate) fn is_link(metadata: &Metadata) -> bool {
    let linked = metadata.file_type().is_symlink();
    #[cfg(windows)]
    {
        use std::os::windows::fs::MetadataExt;
        linked || metadata.file_attributes() & 0x400 != 0
    }
    #[cfg(not(windows))]
    {
        linked
    }
}

pub(crate) fn reject_links(path: &Path) -> Result<(), Error> {
    for ancestor in path.ancestors() {
        if ancestor.as_os_str().is_empty() {
            continue;
        }
        match std::fs::symlink_metadata(ancestor) {
            Ok(metadata) if is_link(&metadata) => return Err(Error::Configuration),
            Ok(_) => {}
            Err(error) if error.kind() == std::io::ErrorKind::NotFound => {}
            Err(error) => return Err(error.into()),
        }
    }
    Ok(())
}

/// Atomically replace a private file; establish owner-only access before writing.
pub fn write_private(path: &Path, bytes: &[u8]) -> Result<(), Error> {
    reject_links(path)?;
    let parent = path
        .parent()
        .filter(|p| !p.as_os_str().is_empty())
        .unwrap_or(Path::new("."));
    let temp = parent.join(format!(".private-{}", crate::random_name()));
    let result = (|| {
        let mut options = OpenOptions::new();
        options.write(true).create_new(true);
        #[cfg(windows)]
        {
            use std::os::windows::fs::OpenOptionsExt;
            options.access_mode(0x4000_0000 | 0x0004_0000);
        }
        #[cfg(unix)]
        {
            use std::os::unix::fs::OpenOptionsExt;
            options.mode(0o600);
        }
        let mut file = options.open(&temp)?;
        protect(&file)?;
        file.write_all(bytes)?;
        file.sync_all()?;
        drop(file);
        std::fs::rename(&temp, path)?;
        Ok(())
    })();
    if result.is_err() {
        let _ = std::fs::remove_file(&temp);
    }
    result
}

/// Read an existing private regular file, rejecting links and tightening access.
pub fn read_private(path: &Path) -> Result<Vec<u8>, Error> {
    reject_links(path)?;
    let mut options = OpenOptions::new();
    options.read(true);
    #[cfg(windows)]
    {
        use std::os::windows::fs::OpenOptionsExt;
        // WRITE_DAC is required to replace an inherited ACL before reading.
        options.access_mode(0x8000_0000 | 0x0004_0000);
    }
    let mut file = options.open(path)?;
    let metadata = file.metadata()?;
    if is_link(&metadata) || !metadata.is_file() {
        return Err(Error::Configuration);
    }
    protect(&file)?;
    use std::io::Read;
    let mut bytes = Vec::new();
    file.read_to_end(&mut bytes)?;
    Ok(bytes)
}

#[cfg(unix)]
fn protect(file: &File) -> Result<(), Error> {
    use std::os::unix::fs::PermissionsExt;
    file.set_permissions(std::fs::Permissions::from_mode(0o600))?;
    Ok(())
}

#[cfg(windows)]
fn protect(file: &File) -> Result<(), Error> {
    use std::os::windows::io::AsRawHandle;
    use windows::{
        Win32::{
            Foundation::{HANDLE, HLOCAL, LocalFree},
            Security::{
                Authorization::{
                    ConvertStringSecurityDescriptorToSecurityDescriptorW, SDDL_REVISION_1,
                },
                DACL_SECURITY_INFORMATION, PROTECTED_DACL_SECURITY_INFORMATION,
                PSECURITY_DESCRIPTOR, SetKernelObjectSecurity,
            },
        },
        core::w,
    };
    let mut descriptor = PSECURITY_DESCRIPTOR::default();
    // Owner Rights is the file owner, not any inherited group or other account.
    // The fresh empty file has no secret bytes until this protected DACL succeeds.
    unsafe {
        ConvertStringSecurityDescriptorToSecurityDescriptorW(
            w!("D:P(A;;FA;;;OW)"),
            SDDL_REVISION_1,
            &mut descriptor,
            None,
        )
        .map_err(|_| std::io::Error::last_os_error())?;
        let result = SetKernelObjectSecurity(
            HANDLE(file.as_raw_handle()),
            DACL_SECURITY_INFORMATION | PROTECTED_DACL_SECURITY_INFORMATION,
            descriptor,
        );
        let _ = LocalFree(Some(HLOCAL(descriptor.0)));
        result.map_err(|_| std::io::Error::last_os_error())?;
    }
    Ok(())
}

#[cfg(not(any(unix, windows)))]
fn protect(_: &File) -> Result<(), Error> {
    Err(Error::Configuration)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::TestDir;

    #[test]
    fn private_store_replaces_and_reads_without_leaving_temporaries() {
        let dir = TestDir::new();
        let path = dir.0.join("identity.pkcs8");
        write_private(&path, b"synthetic-a").unwrap();
        write_private(&path, b"synthetic-b").unwrap();
        assert_eq!(read_private(&path).unwrap(), b"synthetic-b");
        assert_eq!(std::fs::read_dir(&dir.0).unwrap().count(), 1);
        assert!(read_private(&dir.0).is_err());
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            assert_eq!(
                std::fs::metadata(path).unwrap().permissions().mode() & 0o777,
                0o600
            );
        }
    }

    #[cfg(windows)]
    #[test]
    fn windows_private_file_dacl_is_protected_and_owner_only() {
        use std::os::windows::io::AsRawHandle;
        use windows::{
            Win32::{
                Foundation::{HANDLE, HLOCAL, LocalFree},
                Security::{
                    Authorization::{
                        ConvertSecurityDescriptorToStringSecurityDescriptorW, SDDL_REVISION_1,
                    },
                    DACL_SECURITY_INFORMATION, GetKernelObjectSecurity, PSECURITY_DESCRIPTOR,
                },
            },
            core::PWSTR,
        };
        let dir = TestDir::new();
        let path = dir.0.join("identity.pkcs8");
        write_private(&path, b"synthetic").unwrap();
        let file = File::open(path).unwrap();
        let handle = HANDLE(file.as_raw_handle());
        let mut required = 0;
        unsafe {
            let _ = GetKernelObjectSecurity(
                handle,
                DACL_SECURITY_INFORMATION.0,
                None,
                0,
                &mut required,
            );
            assert!(required > 0);
            let mut descriptor = vec![0u32; (required as usize).div_ceil(4)];
            let descriptor = PSECURITY_DESCRIPTOR(descriptor.as_mut_ptr().cast());
            GetKernelObjectSecurity(
                handle,
                DACL_SECURITY_INFORMATION.0,
                Some(descriptor),
                required,
                &mut required,
            )
            .unwrap();
            let mut sddl = PWSTR::null();
            ConvertSecurityDescriptorToStringSecurityDescriptorW(
                descriptor,
                SDDL_REVISION_1,
                DACL_SECURITY_INFORMATION,
                &mut sddl,
                None,
            )
            .unwrap();
            let value = sddl.to_string().unwrap();
            let _ = LocalFree(Some(HLOCAL(sddl.0.cast())));
            assert_eq!(value, "D:P(A;;FA;;;OW)");
        }
    }
}
