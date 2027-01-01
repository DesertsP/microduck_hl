use std::{env, path::PathBuf, process::Command};

fn main() {
    let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
    let target = env::var("TARGET").unwrap().replace('-', "_");
    let tool = |var: &str, default: &str| {
        let key = format!("{var}_{target}");
        println!("cargo:rerun-if-env-changed={key}");
        env::var(&key)
            .or_else(|_| env::var(var))
            .unwrap_or_else(|_| default.to_owned())
    };
    println!("cargo:rerun-if-changed=src/native_walk.c");
    let obj = out.join("walk.o");
    assert!(
        Command::new(tool("CC", "cc"))
            .args([
                "-std=c11",
                "-O2",
                "-ffp-contract=off",
                "-fPIC",
                "-fvisibility=hidden",
                "-Dcontrol=md_walk_step",
                "-c",
                "src/native_walk.c",
                "-o"
            ])
            .arg(&obj)
            .status()
            .unwrap()
            .success()
    );
    assert!(
        Command::new(tool("AR", "ar"))
            .arg("crs")
            .arg(out.join("libmdwalk.a"))
            .arg(obj)
            .status()
            .unwrap()
            .success()
    );
    println!("cargo:rustc-link-search=native={}", out.display());
    println!("cargo:rustc-link-lib=static=mdwalk");
    println!("cargo:rustc-link-lib=m");
}
