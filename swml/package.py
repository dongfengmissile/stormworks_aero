"""Package native SWML builds for the launcher's Add mod dialog."""
import argparse
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

ROOT = Path(__file__).resolve().parents[1]
MODS = {
    "aero": "aero.dll",
    "mechanisms": "mechanisms.dll",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dll_dir", type=Path)
    parser.add_argument("output_dir", type=Path)
    args = parser.parse_args()
    args.output_dir.mkdir(parents=True, exist_ok=True)

    for mod, dll in MODS.items():
        mod_root = ROOT / "swml" / mod
        with ZipFile(args.output_dir / f"{mod}_swml.zip", "w", ZIP_DEFLATED) as archive:
            archive.write(args.dll_dir / dll, f"{mod}/{mod}.dll")
            archive.write(mod_root / "mod.ini", f"{mod}/mod.ini")
            archive.write(mod_root / "README.md", f"{mod}/README.md")
            archive.write(ROOT / "LICENSE", f"{mod}/LICENSE")
            archive.write(ROOT / "THIRD_PARTY_NOTICES.txt", f"{mod}/THIRD_PARTY_NOTICES.txt")
            assets_dir = mod_root / "assets"
            if assets_dir.is_dir():
                for path in sorted(assets_dir.rglob("*")):
                    if path.is_file():
                        rel = path.relative_to(assets_dir).as_posix()
                        archive.write(path, f"{mod}/assets/{rel}")


if __name__ == "__main__":
    main()
