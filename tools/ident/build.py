"""Build a sealed copy. Never select a new XRobot config in the user's tree."""
import argparse
import hashlib
import json
import shutil
import subprocess
from pathlib import Path
import yaml

SYS = Path(__file__).resolve().parents[2]
ROOT = SYS.parent
LIB = Path("Middlewares/Third_Party/LibXR")
OUT = ROOT / "build/ident"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(*cmd, cwd=ROOT):
    return subprocess.check_output(cmd, cwd=cwd).decode("utf8", "replace").strip()


def copy(src, dst, git=False):
    exclude = ["build", "__pycache__", ".cache", ".venv"] + ([] if git else [".git"])
    if src.is_dir():
        shutil.copytree(src, dst, ignore=shutil.ignore_patterns(*exclude))
    else:
        shutil.copy2(src, dst)


def snapshot(dst):
    dst.mkdir(parents=True)
    for name in ["CMakeLists.txt", "CMakePresets.json", "cmake", "Core", "Drivers",
                 "Middlewares", "User", "Modules", ".clang-format", ".config.yaml",
                 "xrobot.lock", "CtrBoard-H7_ALL.ioc", "startup_stm32h723xx.s",
                 "STM32H723xG_flash.ld"]:
        copy(ROOT/name, dst/name, git=name == "Modules")
    evidence = dst.parent/"inputs"
    evidence.mkdir()
    copy(SYS, evidence/"SysID")
    copy(ROOT/"User/xrobot_main.hpp", evidence/"sentry.hpp")
    repos = {"helm": ROOT, "SysID": SYS, "LibXR": ROOT/LIB}
    repos.update({p.parent.name+"-"+p.name:p for p in (ROOT/"Modules").glob("*/*") if (p/".git").exists()})
    versions = {}
    for name, repo in repos.items():
        versions[name] = dict(commit=run("git", "rev-parse", "HEAD", cwd=repo),
                              status=run("git", "status", "--porcelain", "-uall", cwd=repo))
        (evidence/(name+".patch")).write_bytes(subprocess.check_output(
            ["git", "diff", "--binary", "HEAD"], cwd=repo))
    for tool in ["cmake", "ninja", "xrobot", "arm-none-eabi-g++", "python", "g++"]:
        versions[tool] = run(tool, "--version").splitlines()[0]
    (evidence/"versions.json").write_text(json.dumps(versions, indent=2))


def pin(src, lock):
    # setup resolves manifests from HEAD. Seal dirty module inputs exclusively
    # in physically independent copies under the build output.
    for key, entry in lock["modules"].items():
        repo = src/"Modules"/key
        if not (repo/".git").is_dir() or OUT not in repo.resolve().parents:
            raise ValueError("expected a private module copy")
        if run("git", "rev-parse", "HEAD", cwd=repo) != entry["commit"]:
            raise ValueError("checkout differs from lock: "+key)
        if run("git", "status", "--porcelain", cwd=repo):
            run("git", "add", "-A", cwd=repo)
            tree = run("git", "write-tree", cwd=repo)
            entry["commit"] = run("git", "-c", "user.name=Build", "-c",
                "user.email=build@localhost", "commit-tree", tree, "-p",
                "HEAD", "-m", "Isolated input snapshot", cwd=repo)
            run("git", "update-ref", "--no-deref", "HEAD", entry["commit"], cwd=repo)
    (src/"xrobot.lock").write_text(yaml.safe_dump(lock, sort_keys=False))


def stage_sysid(src, destination):
    # A submodule's .git is a pointer into Helm. Give the build its own Git
    # directory and index before sealing the captured working tree.
    run("git", "clone", "--quiet", "--no-local", "--no-checkout", str(SYS), str(destination))
    run("git", "read-tree", "HEAD", cwd=destination)
    run("git", "remote", "set-url", "origin",
        run("git", "remote", "get-url", "origin", cwd=SYS), cwd=destination)
    shutil.copytree(src.parent/"inputs/SysID", destination, dirs_exist_ok=True)


def stage_helm(src, port):
    # Only this isolated product has the zero-only entry points. Leave the
    # installed drivers and the normal User/*.cpp source glob unchanged.
    for file in ("IdentBus.hpp", "ident_board.cpp", "helm_auto_ident.yaml", "AutoGimbalControlPort.hpp"):
        copy(port/file, src/"User"/file)
    for key in ("QDU-Robomaster/DR16", "xiaoshuaijie/AutoGimbal"):
        repo = src/"Modules"/key
        if not (repo/".git").is_dir() or OUT not in repo.resolve().parents:
            raise ValueError("expected a private module copy")
        patch = port/(repo.name+".patch")
        run("git", "apply", "--ignore-space-change", str(patch), cwd=repo)


def configure(src, mode):
    modules = src/"Modules"
    extra = "QDU-Robomaster/SysID"
    stage_sysid(src, modules/extra)
    lock = yaml.safe_load((src/"xrobot.lock").read_bytes())
    if mode == "standalone":
        qdu = ROOT.parent/"laoda/bsp-dev-mc02"
        other = yaml.safe_load((qdu/"xrobot.lock").read_bytes())
        for key in ["QDU-Robomaster/Motor", "QDU-Robomaster/RMMotor"]:
            copy(qdu/"Modules"/key, modules/key, git=True)
            lock["modules"][key] = other["modules"][key]
        copy(SYS/"examples/modules.yaml", modules/"modules.yaml")
        config = "small_yaw"
        # Rebind only BSP peripherals in the copy. Keep the original sample portable.
        example = (SYS/"examples/small_yaw.yaml").read_text(encoding="utf8")
        for old, new in [("ACCL_CS","ACC_CS"), ("spi1","spi2"), ("pwm_tim10_ch1","imu_heater_pwm")]:
            example = example.replace(old, new)
        (src/"User/small_yaw.yaml").write_text(example, encoding="utf8")
        # Only this compile fixture has a 73,856 B embedded standalone capture.
        # Keep its entire zeroed BSS together (including _sbss) in D1.
        ld = src/"STM32H723xG_flash.ld"
        text = ld.read_text(encoding="utf8")
        i, j = text.index("  .tbss ("), text.index("  /* User_heap_stack")
        ld.write_text(text[:i]+text[i:j].replace(">DTCMRAM", ">RAM_D1")+text[j:], encoding="utf8")
    else:
        config = "helm_auto_ident"
        stage_helm(src, modules/extra/"ports/helm")
        # Include the bus declarations before XRobot's generated constructors.
        with (src/"CMakeLists.txt").open("a", encoding="utf8") as f:
            f.write("""
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE HELM_IDENT_ZERO_ONLY=1)
set_source_files_properties(User/app_main.cpp PROPERTIES COMPILE_OPTIONS "-include;IdentBus.hpp")
""")
        import secrets
        build_id = secrets.randbelow(0xfffffffe)+1
        (src/"User/IdentBuild.hpp").write_text(f"#define IDENT_BUILD_ID {build_id}u\n")
        with (modules/"modules.yaml").open("a", encoding="utf8") as f:
            f.write("\n  - "+extra+"@main\n")
    lock["modules"][extra] = dict(repo=run("git", "remote", "get-url", "origin", cwd=SYS),
        source="https://qdu-robomaster.github.io/qdu-future-modules/index.yaml",
        requested="main", resolved_ref="main", ref_kind="branch",
        commit=run("git","rev-parse","HEAD",cwd=SYS))
    requests = yaml.safe_load((modules/"modules.yaml").read_bytes())["modules"]
    lock["requests"] = [dict(id=k.partition("@")[0], ref=k.partition("@")[2] or None)
                        for k in sorted(requests)]
    if mode == "standalone":
        lock["modules"] = {r["id"]:lock["modules"][r["id"]] for r in lock["requests"]}
    pin(src, lock)
    # Only the selected product belongs to this isolated BSP.
    other_configs = src.parent/"unused"
    other_configs.mkdir()
    for path in (src/"User").glob("*.yaml"):
        if path.stem not in [config, "libxr_config"]:
            path.rename(other_configs/path.name)
    return config


def build(mode, name, jobs=1):
    base = OUT/name
    src = base/"src"
    snapshot(src)
    config = "helm_auto"
    if mode != "normal":
        config = configure(src, mode)
    log = base/"commands.log"
    def invoke(*args):
        with log.open("ab") as f:
            f.write(("\n$ "+" ".join(args)+"\n").encode())
            f.flush()
            subprocess.run(args, cwd=src, stdout=f, stderr=subprocess.STDOUT, check=True)
    invoke("xrobot", "gen", "-c", "User/"+config+".yaml")
    if mode != "normal":
        invoke("xrobot", "setup", "--offline", "--frozen")
    invoke("cmake", "--preset", "Debug")
    invoke("cmake", "--build", "--preset", "Debug", "-j", str(jobs))
    record(base)


def record(base):
    src = base/"src"
    build_id = src/"User/IdentBuild.hpp"
    if build_id.exists():
        elf = src/"build/Debug/CtrBoard-H7_ALL.elf"
        proof = dict(build=int(build_id.read_text().split()[2].rstrip("u")), sha256=digest(elf))
        elf.with_suffix(".ident.json").write_text(json.dumps(proof,indent=2))
    manifest = {str(p.relative_to(base)):digest(p) for p in base.rglob("*")
                if p.is_file() and p != base/"sha256.json" and ".git" not in p.parts and
                ("build" not in p.relative_to(base).parts or p.suffix in [".elf", ".map", ".bin", ".json"])}
    (base/"sha256.json").write_text(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["normal", "standalone", "ident"])
    parser.add_argument("name", help="fresh subdirectory in build/ident")
    parser.add_argument("-j", "--jobs", type=int, default=1)
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("expected at least one build job")
    if Path(args.name).name != args.name or args.name in ("", "..", "."):
        parser.error("expected a single directory name")
    build(args.mode, args.name, args.jobs)
