# スケッチを差分だけビルドする。arduino-cli の「ライブラリ検出」(ファイルを1つずつ順番に
# プリプロセスする処理)を毎回やり直さないので、ヘッダを書き換えたときの再ビルドが速くなる。
#
# 使い方(リポジトリ直下で):
#   python tools/fast_build.py srdc_8_micromouse            差分ビルド
#   python tools/fast_build.py srdc_8_micromouse -u COM5    差分ビルドして書き込む
#   python tools/fast_build.py srdc_8_micromouse --full     arduino-cli でビルドし直す
# ほかの引数(例: --warnings all)は、フルビルドのときの arduino-cli compile にそのまま渡す。
#
# 初回と、取り込むライブラリが変わりうるとき(#include 行・ファイル構成・.ino・sketch.yaml の
# 変更)は、自動で arduino-cli のフルビルドに切り替える。フルビルドのときにリンク以降の
# コマンドを記録し、差分ビルドでは変わったファイルをコンパイルしてから、それを実行し直す。
# ビルド結果は %LOCALAPPDATA%\arduino\fastbuild\<スケッチ名>_<ハッシュ>\build に置く。
import argparse
import concurrent.futures
import hashlib
import json
import locale
import os
import re
import subprocess
import sys
import time

CACHE_ROOT = os.path.join(os.environ.get("LOCALAPPDATA", os.path.expanduser("~")), "arduino", "fastbuild")
SOURCE_EXTS = (".cpp", ".c", ".S", ".h", ".hpp", ".ino")
INCLUDE_RE = re.compile(r"^\s*#\s*include\s*[<\"][^>\"]+[>\"]", re.MULTILINE)
SIZE_KEYS = ("recipe.size.regex", "recipe.size.regex.data", "upload.maximum_size", "upload.maximum_data_size")
STATE_VERSION = 2


def log(*args):
    print("[fast_build]", *args, flush=True)


def decode(data):
    # arduino-cli は UTF-8、cmd などの Windows のコマンドは ANSI コードページで出力する
    try:
        return data.decode("utf-8")
    except UnicodeDecodeError:
        return data.decode(locale.getpreferredencoding(False), "replace")


def read_bytes(path):
    with open(path, "rb") as f:
        return f.read()


def sketch_files(sketch):
    """arduino-cli がビルド先にコピーするソース(直下と src/ 以下)を相対パスで返す。"""
    files = [n for n in os.listdir(sketch) if n.endswith(SOURCE_EXTS) and os.path.isfile(os.path.join(sketch, n))]
    for root, _, names in os.walk(os.path.join(sketch, "src")):
        files += [os.path.relpath(os.path.join(root, n), sketch) for n in names if n.endswith(SOURCE_EXTS)]
    return sorted(files)


def signature(sketch, files):
    """これが変わったら、ライブラリ検出からやり直す(フルビルド)。"""
    h = hashlib.sha256("\n".join(files).encode())
    yaml = os.path.join(sketch, "sketch.yaml")
    if os.path.isfile(yaml):
        h.update(read_bytes(yaml))
    for rel in files:
        data = read_bytes(os.path.join(sketch, rel))
        if rel.endswith(".ino"):
            h.update(data)  # .ino は関数プロトタイプの生成があるので、中身が変わればフルビルド
        else:
            h.update("\n".join(m.strip() for m in INCLUDE_RE.findall(decode(data))).encode())
    return h.hexdigest()


def split_command(line):
    """arduino-cli -v が表示したコマンド行を引数の配列に戻す(引用部分は Go の文字列表記)。"""
    args, i = [], 0
    while i < len(line):
        if line[i] == " ":
            i += 1
            continue
        if line[i] == '"':
            j = i + 1
            while line[j] != '"':
                j += 2 if line[j] == "\\" else 1
            args.append(json.loads(line[i : j + 1]))
            i = j + 1
        else:
            j = line.find(" ", i)
            j = len(line) if j < 0 else j
            args.append(line[i:j])
            i = j
    return args


def is_command(line):
    return line.startswith('"') or line.startswith("cmd /c ")


def show_properties(sketch, extra):
    out = subprocess.run(["arduino-cli", "compile", "--show-properties", *extra, sketch],
                         capture_output=True, check=True).stdout
    props = {}
    for line in decode(out).splitlines():
        key, sep, value = line.partition("=")
        if sep and key in SIZE_KEYS:
            props[key] = value
    return props


def full_build(sketch, build, extra):
    """arduino-cli でビルドし、リンク以降に実行されたコマンドを集める。"""
    cmd = ["arduino-cli", "compile", "-v", "--build-path", build, *extra, sketch]
    log("arduino-cli でフルビルドします(数分かかります)")
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    post, linking = [], False
    for raw in proc.stdout:
        line = decode(raw).rstrip("\r\n")
        if "Linking everything together" in line:
            linking = True
        if linking and is_command(line):
            post.append(split_command(line))
        elif not is_command(line) and not line.startswith(("Using cached library", "以前コンパイルされた")):
            print(line, flush=True)  # コマンド行は長いので表示しない
    if proc.wait() != 0:
        sys.exit(proc.returncode)
    if not post:
        sys.exit("[fast_build] リンクのコマンドをログから取り出せませんでした")
    return post


def sketch_entries(build):
    with open(os.path.join(build, "compile_commands.json"), encoding="utf-8") as f:
        entries = json.load(f)
    prefix = os.path.normcase(os.path.join(build, "sketch")) + os.sep
    return [e for e in entries if os.path.normcase(os.path.normpath(e["file"])).startswith(prefix)]


def sync_sources(sketch, build, files):
    """内容が変わったファイルだけをビルド先へコピーする(更新時刻で依存を判定するため)。
    arduino-cli と同じく、先頭に元のファイルを指す #line を付ける。"""
    changed = []
    for rel in files:
        if rel.endswith(".ino"):
            continue
        src = os.path.join(sketch, rel)
        dst = os.path.join(build, "sketch", rel)
        body = read_bytes(src)
        header = ('#line 1 "' + src.replace("\\", "\\\\") + '"\n').encode()
        if os.path.isfile(dst):
            old = read_bytes(dst)
            if old.startswith(b"#line 1 "):
                first, _, rest = old.partition(b"\n")
                header = first + b"\n"
                if rest == body:
                    continue
        os.makedirs(os.path.dirname(dst), exist_ok=True)
        with open(dst, "wb") as f:
            f.write(header + body)
        changed.append(rel)
    return changed


def deps_of(obj):
    """gcc の -MMD が出した .d から依存ファイルを読む。"""
    try:
        with open(obj[: -len(".o")] + ".d", encoding="utf-8", errors="replace") as f:
            text = f.read().replace("\\\n", " ")
    except FileNotFoundError:
        return None
    _, _, body = text.partition(": ")
    return [p.replace("\\ ", " ") for p in re.findall(r"(?:\\ |\S)+", body)]


def stale(entry):
    args = entry["arguments"]
    obj = args[args.index("-o") + 1]
    if not os.path.isfile(obj):
        return True
    deps = deps_of(obj)
    if deps is None:
        return True
    t = os.path.getmtime(obj)
    return any(not os.path.isfile(d) or os.path.getmtime(d) > t for d in deps)


def needs_link(post, entries):
    """前回のリンクが途中で失敗したときなど、.elf が .o より古ければリンクし直す。"""
    link = post[0]
    elf = link[link.index("-o") + 1]
    if not os.path.isfile(elf):
        return True
    t = os.path.getmtime(elf)
    return any(os.path.getmtime(e["arguments"][e["arguments"].index("-o") + 1]) > t for e in entries)


def compile_one(entry):
    r = subprocess.run(entry["arguments"], cwd=entry["directory"], capture_output=True)
    return entry, r.returncode, decode(r.stdout + r.stderr)


def run_post(post, props):
    for args in post:
        r = subprocess.run(args, capture_output=True)
        out = decode(r.stdout + r.stderr)
        if r.returncode != 0:
            print(subprocess.list2cmdline(args))
            print(out)
            sys.exit(f"[fast_build] リンク以降のコマンドが失敗しました (exit {r.returncode})")
        if os.path.basename(args[0]).endswith("-size") and props:
            print_size(out, props)


def print_size(out, props):
    def total(key):
        rx = re.compile(props[key], re.MULTILINE)
        return sum(int(m.group(1)) for m in rx.finditer(out))
    flash, data = total("recipe.size.regex"), total("recipe.size.regex.data")
    fmax, dmax = int(props["upload.maximum_size"]), int(props["upload.maximum_data_size"])
    log(f"フラッシュ {flash}/{fmax} バイト ({flash * 100 // fmax}%)  グローバル変数 {data}/{dmax} バイト ({data * 100 // dmax}%)")


def main():
    ap = argparse.ArgumentParser(description="スケッチを差分だけビルドする")
    ap.add_argument("sketch", help="スケッチのフォルダ")
    ap.add_argument("--full", action="store_true", help="arduino-cli でビルドし直す")
    ap.add_argument("-u", "--upload", metavar="PORT", help="ビルド後に書き込むシリアルポート (例: COM5)")
    # 論理コア数まで増やすと、ノートPCではかえって遅くなった(i7-1355U で 12 並列より 6 並列が速い)
    ap.add_argument("-j", "--jobs", type=int, default=min(6, os.cpu_count() or 1), help="並列コンパイル数 (既定: 6)")
    args, extra = ap.parse_known_args()
    # arduino-cli の出力(UTF-8)とそろえる。パイプのときに cp932 で書いて文字化けするのを防ぐ
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")

    start = time.monotonic()
    sketch = os.path.abspath(args.sketch).rstrip("\\/")
    files = sketch_files(sketch)
    if not any(f.endswith(".ino") for f in files):
        sys.exit(f"[fast_build] スケッチ(.ino)が見つかりません: {sketch}")
    key = hashlib.md5(os.path.normcase(sketch).encode()).hexdigest()[:8]
    cache = os.path.join(CACHE_ROOT, f"{os.path.basename(sketch)}_{key}")
    build = os.path.join(cache, "build")
    state_path = os.path.join(cache, "state.json")
    sig = signature(sketch, files)

    state = None
    if not args.full and os.path.isfile(state_path):
        with open(state_path, encoding="utf-8") as f:
            state = json.load(f)
        if state.get("version") != STATE_VERSION or state.get("extra") != extra:
            state = None
        elif state.get("signature") != sig:
            log("#include 行やファイル構成が変わったのでフルビルドします")
            state = None

    if state is None:
        os.makedirs(cache, exist_ok=True)
        if os.path.isfile(state_path):
            os.remove(state_path)  # 途中で失敗したときに古い記録を使わない
        post = full_build(sketch, build, extra)
        state = {"version": STATE_VERSION, "signature": sig, "extra": extra, "post": post,
                 "size": show_properties(sketch, extra)}
        with open(state_path, "w", encoding="utf-8") as f:
            json.dump(state, f, ensure_ascii=False, indent=1)
    else:
        changed = sync_sources(sketch, build, files)
        if changed:
            log("変更:", ", ".join(changed))
        all_entries = sketch_entries(build)
        entries = [e for e in all_entries if stale(e)]
        if entries or needs_link(state["post"], all_entries):
            if entries:
                log(f"{len(entries)} ファイルをコンパイルします")
            failed = False
            with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, args.jobs)) as ex:
                for entry, code, out in ex.map(compile_one, entries):
                    print(f"  {'NG' if code else 'OK'} {os.path.basename(entry['file'])}", flush=True)
                    if out.strip():
                        print(out.rstrip(), flush=True)
                    failed |= code != 0
            if failed:
                sys.exit("[fast_build] コンパイルに失敗しました")
            log("リンクします")
            run_post(state["post"], state.get("size"))
        else:
            log("変更はありません")

    log(f"完了 ({time.monotonic() - start:.1f} 秒)  出力先: {build}")
    if args.upload:
        cmd = ["arduino-cli", "upload", "-p", args.upload, "--input-dir", build, sketch]
        log(" ".join(cmd))
        sys.exit(subprocess.run(cmd).returncode)


if __name__ == "__main__":
    main()
