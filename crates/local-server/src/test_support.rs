use crate::random_name;
use std::path::PathBuf;

pub struct TestDir(pub PathBuf);
impl TestDir {
    pub fn new() -> Self {
        let path = std::env::temp_dir().join(format!("tc-mocap-test-{}", random_name()));
        std::fs::create_dir(&path).expect("test directory");
        Self(path)
    }
}
impl Drop for TestDir {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}
