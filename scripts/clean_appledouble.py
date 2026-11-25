"""
Deletes macOS `._*` files before every build.

Why this is needed: the repo may live on an exFAT disk, which does not support
extended attributes. macOS then stores them in sidecar files named `._whatever`
and creates one every time a file is written. The problem is that PlatformIO
walks the project with globs such as `*.cpp`, so it finds
`._test_logic.cpp` and tries to compile it -- an AppleDouble binary that the
compiler rejects with "source file is not valid UTF-8".

Cleaning them by hand does not help: they come back on the next save. That is
why they are removed on every build.

It does not touch `.git/`: they also show up there (and make git print
"non-monotonic index"), but deleting files inside the internal repository from
a build script would be overstepping. For that, run:  dot_clean -m .
"""
import os

Import("env")  # noqa: F821  (injected by PlatformIO)


def clean(directory):
    removed = 0
    for root, subdirs, files in os.walk(directory):
        subdirs[:] = [d for d in subdirs if d != ".git"]
        for f in files:
            if f.startswith("._"):
                try:
                    os.remove(os.path.join(root, f))
                    removed += 1
                except OSError:
                    pass
    return removed


n = clean(env["PROJECT_DIR"])  # noqa: F821
if n:
    print("[gardener] %d macOS '._' files removed before building" % n)
