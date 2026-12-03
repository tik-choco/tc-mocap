fn main() {
    for path in ["cpp/driver.cpp", "vendor/openvr/openvr_driver.h"] {
        println!("cargo:rerun-if-changed={path}");
    }
    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() != Ok("windows")
        || std::env::var("CARGO_CFG_TARGET_ENV").as_deref() != Ok("msvc")
    {
        return;
    }

    cc::Build::new()
        .cpp(true)
        .file("cpp/driver.cpp")
        .include("vendor/openvr")
        .flag("/std:c++17")
        .flag("/EHsc")
        .warnings(true) // /W4 on MSVC.
        .warnings_into_errors(true)
        .compile("tc_mocap_openvr_shim");
}
