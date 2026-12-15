//! Compiles the C++ shim and links the pylon SDK found under `PYLON_ROOT`
//! (default `/opt/pylon`).
fn main() {
    // The IOC head mounts on `ad_plugins_rs::ioc`, which is `tokio_backend`
    // only; a cfg set by a dependency's build script is not visible here, so
    // it is derived again from the same two inputs epics-rs uses.
    println!("cargo::rustc-check-cfg=cfg(exec_backend)");
    println!("cargo::rustc-check-cfg=cfg(tokio_backend)");
    println!("cargo::rerun-if-env-changed=EPICS_RS_BUILD_EXEC_BACKEND");
    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    let requested = std::env::var("EPICS_RS_BUILD_EXEC_BACKEND").unwrap_or_default();
    if matches!(target_os.as_str(), "rtems" | "vxworks") || requested == "thread" {
        println!("cargo::rustc-cfg=exec_backend");
    } else {
        println!("cargo::rustc-cfg=tokio_backend");
    }

    println!("cargo::rerun-if-env-changed=PYLON_ROOT");
    println!("cargo::rerun-if-changed=shim/pylon_shim.cpp");
    println!("cargo::rerun-if-changed=shim/pylon_shim.h");

    let root = std::env::var("PYLON_ROOT").unwrap_or_else(|_| "/opt/pylon".to_string());
    let include = format!("{root}/include");
    let lib = format!("{root}/lib");
    if !std::path::Path::new(&include)
        .join("pylon/PylonIncludes.h")
        .exists()
    {
        panic!("pylon SDK not found under {root}; set PYLON_ROOT");
    }

    cc::Build::new()
        .cpp(true)
        .std("c++14")
        .include(&include)
        .include("shim")
        .flag("-Wno-unknown-pragmas")
        .flag("-Wno-unused-parameter")
        .flag("-Wno-deprecated-declarations")
        // Raised by the SDK headers themselves.
        .flag("-Wno-overloaded-virtual")
        .flag("-Wno-deprecated-copy")
        .file("shim/pylon_shim.cpp")
        .compile("pylonshim");

    println!("cargo::rustc-link-search=native={lib}");
    // The SDK names its GenApi libraries after their version; take whichever
    // pair this installation ships.
    let mut genapi = Vec::new();
    for entry in std::fs::read_dir(&lib).expect("pylon lib directory") {
        let name = entry.unwrap().file_name().into_string().unwrap();
        if let Some(stem) = name.strip_prefix("lib").and_then(|n| n.strip_suffix(".so"))
            && (stem.starts_with("GenApi_") || stem.starts_with("GCBase_"))
        {
            genapi.push(stem.to_string());
        }
    }
    for l in ["pylonbase", "pylonutility"]
        .into_iter()
        .map(String::from)
        .chain(genapi)
    {
        println!("cargo::rustc-link-lib=dylib={l}");
    }
    println!("cargo::rustc-link-arg=-Wl,-rpath,{lib}");
    println!("cargo::rustc-link-arg=-Wl,-E");
}
