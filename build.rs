use std::env;
use std::fs;
use std::path::PathBuf;
use std::process::Command;

fn compile_c(cc: &str, args: &[&str], src: &str, obj: &PathBuf) {
    let status = Command::new(cc)
        .args(args)
        .arg("-c")
        .arg(src)
        .arg("-o")
        .arg(obj)
        .status()
        .unwrap_or_else(|e| panic!("failed to invoke C compiler `{cc}` on {src}: {e}"));
    assert!(status.success(), "C compilation failed for {src}");
}

fn main() {
    println!("cargo:rerun-if-changed=firmware/hrm_kernel.c");
    println!("cargo:rerun-if-changed=firmware/hrm_kernel.h");
    println!("cargo:rerun-if-changed=firmware/hrm_protocol.h");
    println!("cargo:rerun-if-changed=src/os_linux.c");

    let out_dir = PathBuf::from(env::var("OUT_DIR").expect("OUT_DIR"));
    let cc = env::var("CC").unwrap_or_else(|_| "cc".to_string());
    let ar = env::var("AR").unwrap_or_else(|_| "ar".to_string());
    let target_os = env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();

    let mut objects = Vec::new();

    let kernel_obj = out_dir.join("hrm_kernel.o");
    compile_c(
        &cc,
        &[
            "-std=c99",
            "-O2",
            "-Wall",
            "-Wextra",
            "-Werror",
            "-pedantic",
            "-Wconversion",
            "-Ifirmware",
        ],
        "firmware/hrm_kernel.c",
        &kernel_obj,
    );
    objects.push(kernel_obj);

    if target_os == "linux" {
        let os_obj = out_dir.join("os_linux.o");
        compile_c(
            &cc,
            &[
                "-std=c11",
                "-D_GNU_SOURCE",
                "-O2",
                "-Wall",
                "-Wextra",
                "-Werror",
            ],
            "src/os_linux.c",
            &os_obj,
        );
        objects.push(os_obj);
    }

    let archive = out_dir.join("libhrm_native.a");
    let _ = fs::remove_file(&archive);
    let status = Command::new(&ar)
        .arg("crs")
        .arg(&archive)
        .args(&objects)
        .status()
        .unwrap_or_else(|e| panic!("failed to invoke archiver `{ar}`: {e}"));
    assert!(status.success(), "archiving libhrm_native.a failed");

    println!("cargo:rustc-link-search=native={}", out_dir.display());
    println!("cargo:rustc-link-lib=static=hrm_native");
}
