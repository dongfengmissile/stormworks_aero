#!/usr/bin/env python3
"""Stage a self-contained SWML Rust template directory (`swml/<id>/`) from the Cargo workspace.

Usage:
    python3 swml/stage.py mechanisms
    python3 swml/stage.py aero
    python3 swml/stage.py all
"""
import argparse
import os
from pathlib import Path
import re
import shutil
import sys
import tarfile

ROOT = Path(__file__).resolve().parent.parent
CARGO_HOME = Path(os.environ.get("CARGO_HOME") or (Path.home() / ".cargo"))
CARGO_SRC = CARGO_HOME / "registry" / "src"
CARGO_CACHE = CARGO_HOME / "registry" / "cache"

CORE_SKIP = {
    "hang.rs",
    "host/standalone.rs",
}

REENTRANT_MUTEX_RS = """\
use std::sync::{Condvar, Mutex};
use std::thread::{self, ThreadId};

struct ReentrantMutex<T> {
    state: Mutex<(Option<ThreadId>, usize)>,
    cvar: Condvar,
    _data: T,
}

impl ReentrantMutex<()> {
    const fn new() -> Self {
        Self { state: Mutex::new((None, 0)), cvar: Condvar::new(), _data: () }
    }
    fn lock(&self) -> ReentrantGuard<'_> {
        let me = thread::current().id();
        let mut s = self.state.lock().unwrap_or_else(|e| e.into_inner());
        while let Some(owner) = s.0 {
            if owner == me {
                break;
            }
            s = self.cvar.wait(s).unwrap_or_else(|e| e.into_inner());
        }
        s.0 = Some(me);
        s.1 += 1;
        ReentrantGuard(self)
    }
}

struct ReentrantGuard<'a>(&'a ReentrantMutex<()>);
impl Drop for ReentrantGuard<'_> {
    fn drop(&mut self) {
        let mut s = self.0.state.lock().unwrap_or_else(|e| e.into_inner());
        s.1 -= 1;
        if s.1 == 0 {
            s.0 = None;
            self.0.cvar.notify_one();
        }
    }
}
"""

CIMGUI_CONFIG_H = """\
#pragma once
#define IMGUI_USE_WCHAR32
#define CIMGUI_NO_EXPORT
#define IMGUI_DISABLE_WIN32_FUNCTIONS
#define IMGUI_DISABLE_OSX_FUNCTIONS
"""


def find_cached_crate(prefix: str) -> Path:
    matches = sorted(CARGO_SRC.glob(f"*/{prefix}*"))
    if matches:
        return matches[-1]
    crates = sorted(CARGO_CACHE.glob(f"*/{prefix}*.crate"))
    if not crates:
        raise SystemExit(f"crate {prefix}* not found in {CARGO_SRC} or {CARGO_CACHE}; run cargo fetch first")
    crate_file = crates[-1]
    dest_root = CARGO_SRC / crate_file.parent.name
    dest_root.mkdir(parents=True, exist_ok=True)
    with tarfile.open(crate_file, "r:gz") as tf:
        tf.extractall(dest_root, filter="data")
    matches = sorted(CARGO_SRC.glob(f"*/{prefix}*"))
    if not matches:
        raise SystemExit(f"failed to extract {crate_file}")
    return matches[-1]


def copy_license_files(src: Path, dst: Path) -> None:
    for p in src.iterdir():
        if p.is_file() and p.name.upper().startswith(("LICENSE", "COPYING", "COPYRIGHT", "NOTICE")):
            shutil.copy2(p, dst / p.name)


def vendor_simple_crate(prefix: str, dst: Path) -> None:
    src = find_cached_crate(prefix)
    dst.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src / "Cargo.toml", dst / "Cargo.toml")
    shutil.copytree(src / "src", dst / "src")
    copy_license_files(src, dst)


def vendor_imgui(third_party: Path, cimgui_dst: Path) -> None:
    vendor_simple_crate("bitflags-1.3.", third_party / "bitflags")
    vendor_simple_crate("cfg-if-1.", third_party / "cfg-if")
    vendor_simple_crate("chlorine-1.", third_party / "chlorine")
    vendor_simple_crate("mint-0.5.", third_party / "mint")

    # Pure-Rust imgui-sys (C++ compiled directly by SWML CMake from src/cimgui/)
    sys_src = find_cached_crate("imgui-sys-0.12.")
    sys_dst = third_party / "imgui-sys"
    (sys_dst / "src").mkdir(parents=True, exist_ok=True)
    shutil.copy2(sys_src / "src" / "lib.rs", sys_dst / "src" / "lib.rs")
    shutil.copy2(sys_src / "src" / "bindings.rs", sys_dst / "src" / "bindings.rs")
    copy_license_files(sys_src, sys_dst)
    (sys_dst / "Cargo.toml").write_text(
        '[package]\n'
        'name = "imgui-sys"\n'
        'version = "0.12.0"\n'
        'edition = "2021"\n'
        'license = "MIT OR Apache-2.0"\n\n'
        '[dependencies]\n'
        'cfg-if = "1"\n'
        'chlorine = "1.0.7"\n'
        'mint = "0.5.6"\n',
        encoding="utf-8",
    )

    # Pure-Rust imgui (replace 1-line parking_lot::ReentrantMutex with std Mutex+Condvar)
    im_src = find_cached_crate("imgui-0.12.")
    im_dst = third_party / "imgui"
    shutil.copytree(im_src / "src", im_dst / "src")
    # Remove test-only file that imports parking_lot
    test_rs = im_dst / "src" / "test.rs"
    if test_rs.is_file():
        test_rs.unlink()
    ctx_path = im_dst / "src" / "context.rs"
    ctx_text = ctx_path.read_text(encoding="utf-8")
    ctx_text = ctx_text.replace("use parking_lot::ReentrantMutex;\n", REENTRANT_MUTEX_RS + "\n")
    ctx_text = ctx_text.replace(
        "static CTX_MUTEX: ReentrantMutex<()> = parking_lot::const_reentrant_mutex(());",
        "static CTX_MUTEX: ReentrantMutex<()> = ReentrantMutex::new();",
    )
    ctx_path.write_text(ctx_text, encoding="utf-8")
    copy_license_files(im_src, im_dst)
    (im_dst / "Cargo.toml").write_text(
        '[package]\n'
        'name = "imgui"\n'
        'version = "0.12.0"\n'
        'edition = "2021"\n'
        'license = "MIT OR Apache-2.0"\n\n'
        '[dependencies]\n'
        'bitflags = "1"\n'
        'cfg-if = "1"\n'
        'imgui-sys = "0.12.0"\n'
        'mint = "0.5.6"\n\n'
        '[features]\n'
        'tables-api = []\n',
        encoding="utf-8",
    )

    # Dear ImGui C++ sources compiled by SWML CMake
    master = sys_src / "third-party" / "imgui-master"
    (cimgui_dst / "imgui").mkdir(parents=True, exist_ok=True)
    for rel in (
        "cimgui.cpp",
        "cimgui.h",
        "imgui/imgui.cpp",
        "imgui/imgui_demo.cpp",
        "imgui/imgui_draw.cpp",
        "imgui/imgui_tables.cpp",
        "imgui/imgui_widgets.cpp",
        "imgui/imgui.h",
        "imgui/imgui_internal.h",
        "imgui/imstb_rectpack.h",
        "imgui/imstb_textedit.h",
        "imgui/imstb_truetype.h",
    ):
        shutil.copy2(master / rel, cimgui_dst / rel)
    (cimgui_dst / "imgui" / "imconfig.h").write_text(CIMGUI_CONFIG_H, encoding="utf-8")


def stage_core(dst: Path) -> None:
    core_src = ROOT / "crates" / "core" / "src"
    for p in sorted(core_src.rglob("*.rs")):
        rel = p.relative_to(core_src).as_posix()
        if rel in CORE_SKIP:
            continue
        out = dst / ("mod.rs" if rel == "lib.rs" else rel)
        out.parent.mkdir(parents=True, exist_ok=True)
        text = p.read_text(encoding="utf-8")
        text = re.sub(r"\bcrate::", "crate::core::", text)
        out.write_text(text, encoding="utf-8")


def stage_mechanisms() -> None:
    out = ROOT / "swml" / "mechanisms"
    src_dst = out / "src"
    if src_dst.exists():
        shutil.rmtree(src_dst)
    shutil.copytree(ROOT / "crates" / "mechanisms" / "src", src_dst)
    # Remove unit-test-only file from community submission tree
    tests_rs = src_dst / "mech" / "tests.rs"
    if tests_rs.is_file():
        tests_rs.unlink()

    for p in sorted(src_dst.rglob("*.rs")):
        text = p.read_text(encoding="utf-8")
        text = re.sub(r"\bstormworks_core::", "crate::core::", text)
        p.write_text(text, encoding="utf-8")

    lib_rs = src_dst / "lib.rs"
    lib_text = lib_rs.read_text(encoding="utf-8")
    lib_text = lib_text.replace(
        "#![allow(non_snake_case)] // crate name matches the DLL name\n",
        "#![allow(non_snake_case)] // crate name matches the DLL name\npub mod core;\n",
        1,
    )
    lib_rs.write_text(lib_text, encoding="utf-8")

    stage_core(src_dst / "core")
    vendor_imgui(src_dst / "third_party", src_dst / "cimgui")

    shutil.copy2(ROOT / "LICENSE", out / "LICENSE")
    (out / "Cargo.toml").write_text(
        '[package]\n'
        'name = "mechanisms"\n'
        'version = "1.2.6"\n'
        'edition = "2021"\n\n'
        '[lib]\n'
        'path = "src/lib.rs"\n\n'
        '[dependencies]\n'
        'swml = { path = "../sdk" }\n'
        'imgui = { path = "src/third_party/imgui", features = ["tables-api"] }\n',
        encoding="utf-8",
    )
    print(f"Staged {out}")


def stage_aero() -> None:
    out = ROOT / "swml" / "aero"
    src_dst = out / "src"
    if src_dst.exists():
        shutil.rmtree(src_dst)
    shutil.copytree(ROOT / "crates" / "aero" / "src", src_dst)

    # Remove standalone-only and unit-test-only files from the community submission tree.
    for rel in (
        "game/midhook.rs",
        "physics/model/tests.rs",
        "rotor/audio/tests.rs",
        "rotor/audio/native/mock.rs",
        "rotor/hubmodel/tests.rs",
        "rotor/hubmodel/zz_probe.rs",
    ):
        p = src_dst / rel
        if p.is_file():
            p.unlink()

    # Strip test-only glslangValidator Command block from fx/glsl.rs.
    glsl_rs = src_dst / "fx" / "glsl.rs"
    glsl_text = glsl_rs.read_text(encoding="utf-8")
    marker = "\n#[cfg(test)]\nmod tests {"
    if marker in glsl_text:
        glsl_text = glsl_text[: glsl_text.index(marker)] + "\n"
        glsl_rs.write_text(glsl_text, encoding="utf-8")

    for p in sorted(src_dst.rglob("*.rs")):
        text = p.read_text(encoding="utf-8")
        text = re.sub(r"\bstormworks_core::", "crate::core::", text)
        p.write_text(text, encoding="utf-8")

    lib_rs = src_dst / "lib.rs"
    lib_text = lib_rs.read_text(encoding="utf-8")
    lib_text = lib_text.replace(
        "#![allow(non_snake_case)] // crate name matches the DLL name\n",
        "#![allow(non_snake_case)] // crate name matches the DLL name\npub mod core;\n",
        1,
    )
    lib_rs.write_text(lib_text, encoding="utf-8")

    stage_core(src_dst / "core")
    vendor_imgui(src_dst / "third_party", src_dst / "cimgui")
    shutil.copy2(ROOT / "swml" / "aero_shims.cpp", src_dst / "shims.cpp")

    assets_dst = out / "assets"
    if assets_dst.exists():
        shutil.rmtree(assets_dst)
    for sub in ("icons", "audio", "hubs", "modjet"):
        shutil.copytree(ROOT / "crates" / "aero" / "assets" / sub, assets_dst / sub)

    shutil.copy2(ROOT / "LICENSE", out / "LICENSE")
    (out / "Cargo.toml").write_text(
        '[package]\n'
        'name = "aero"\n'
        'version = "1.2.5"\n'
        'edition = "2021"\n\n'
        '[lib]\n'
        'path = "src/lib.rs"\n\n'
        '[dependencies]\n'
        'swml = { path = "../sdk" }\n'
        'imgui = { path = "src/third_party/imgui", features = ["tables-api"] }\n',
        encoding="utf-8",
    )
    print(f"Staged {out}")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("mod", choices=["mechanisms", "aero", "all"])
    args = ap.parse_args()
    if args.mod in ("mechanisms", "all"):
        stage_mechanisms()
    if args.mod in ("aero", "all"):
        stage_aero()


if __name__ == "__main__":
    main()
