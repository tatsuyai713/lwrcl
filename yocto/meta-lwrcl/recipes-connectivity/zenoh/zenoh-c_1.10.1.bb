SUMMARY = "zenoh-c, the C API of the Eclipse zenoh protocol"
HOMEPAGE = "https://github.com/eclipse-zenoh/zenoh-c"
LICENSE = "Apache-2.0 | EPL-2.0"
LIC_FILES_CHKSUM = "file://LICENSE;md5=530d837aca648e45704db71dedff39c4"

require zenoh.inc
require zenoh-c-crates.inc

# The commit scripts/install_zenoh.sh builds (ZENOH_C_COMMIT, 1.10.1+14).
# Its Cargo.lock takes the zenoh crates from the zenoh repository at
# ZENOH_SRCREV; fetch that once and point cargo at it.
ZENOH_SRCREV = "9fcd9cb5d364192c3e8a27e66de76f4bc750d1d5"
SRC_URI += " \
    git://github.com/eclipse-zenoh/zenoh-c.git;protocol=https;nobranch=1 \
    git://github.com/eclipse-zenoh/zenoh.git;protocol=https;nobranch=1;name=zenoh;subdir=zenoh-git \
"
SRCREV = "b8df2bb0bca17c14cf2a7b4813199af9f92f101a"
SRCREV_zenoh = "${ZENOH_SRCREV}"
SRCREV_FORMAT = "default_zenoh"
PV .= "+git"

inherit cargo cmake

# cargo_common sets build.target-dir to ${B}/target, but zenoh-c's install
# rules look for the library under ${B}/release/target. The environment
# variable takes precedence over the config file.
export CARGO_TARGET_DIR = "${B}/release/target"

# Same features as scripts/install_zenoh.sh.
EXTRA_OECMAKE = " \
    -DZENOHC_BUILD_WITH_UNSTABLE_API=TRUE \
    -DZENOHC_CARGO_FLAGS='--features=shared-memory;--features=zenoh/transport_serial;--offline' \
    -DZENOHC_CUSTOM_TARGET=${RUST_HOST_SYS} \
    -DZENOHC_BUILD_IN_SOURCE_TREE=FALSE \
    -DCMAKE_INSTALL_PREFIX=${ZENOH_PREFIX} \
"

export CARGO_NET_OFFLINE = "true"
export RUSTFLAGS

# Point every crate of the zenoh workspace at the fetched checkout, and drop
# the git sources from Cargo.lock so --locked builds offline.
python zenoh_c_patch_git_crates() {
    import glob, tomllib
    zenoh = os.path.join(d.getVar('UNPACKDIR'), 'zenoh-git')
    crates = {}
    for manifest in glob.glob(os.path.join(zenoh, '**', 'Cargo.toml'), recursive=True):
        with open(manifest, 'rb') as f:
            pkg = tomllib.load(f).get('package')
        if pkg and 'name' in pkg:
            crates[pkg['name']] = os.path.dirname(manifest)

    import shutil
    lock = os.path.join(d.getVar('S'), 'Cargo.lock')
    lock_orig = lock + '.orig'
    if not os.path.exists(lock_orig):
        shutil.copy(lock, lock_orig)
    with open(lock_orig, 'rb') as f:
        packages = tomllib.load(f)['package']
    wanted = sorted(p['name'] for p in packages
                    if p.get('source', '').startswith('git+https://github.com/eclipse-zenoh/zenoh.git'))
    missing = [c for c in wanted if c not in crates]
    if missing:
        bb.fatal('zenoh crates not found in %s: %s' % (zenoh, ' '.join(missing)))

    with open(os.path.join(d.getVar('CARGO_HOME'), 'config.toml'), 'a') as config:
        config.write('\n[patch."https://github.com/eclipse-zenoh/zenoh.git"]\n')
        for c in wanted:
            config.write('%s = { path = "%s" }\n' % (c, crates[c]))

    with open(lock_orig) as f:
        lines = [l for l in f if not l.startswith('source = "git+https://github.com/eclipse-zenoh/zenoh.git')]
    with open(lock, 'w') as f:
        f.writelines(lines)

    # build.rs runs a second cargo build (build-resources/opaque-types) with
    # a copy of Cargo.lock. That build re-resolves its dependencies, and
    # cargo then tries to fetch the patched git source, which fails offline.
    # Point its zenoh dependencies straight at the checkout instead.
    import re
    opaque = os.path.join(d.getVar('S'), 'build-resources', 'opaque-types', 'Cargo.toml')
    with open(opaque) as f:
        text = f.read()
    def to_path(m):
        if m.group(1) not in crates:
            bb.fatal('zenoh crate %s not found in %s' % (m.group(1), zenoh))
        return '%s = { path = "%s"' % (m.group(1), crates[m.group(1)])
    text = re.sub(r'^([\w-]+) = \{ version = "[^"]*", git = "https://github\.com/eclipse-zenoh/zenoh\.git", branch = "main"',
                  to_path, text, flags=re.M)
    with open(opaque, 'w') as f:
        f.write(text)
}

# cmake.bbclass owns do_configure; write cargo's config first. (No
# destsuffix on the zenoh checkout above, so cargo_common_do_patch_paths
# leaves it alone.)
do_configure[prefuncs] += "cargo_common_do_configure zenoh_c_patch_git_crates"

FILES:${PN} = "${ZENOH_PREFIX}/lib/lib*.so"
FILES:${PN}-dev = "${ZENOH_PREFIX}/include ${ZENOH_PREFIX}/lib/cmake ${ZENOH_PREFIX}/lib/pkgconfig"
FILES:${PN}-staticdev = "${ZENOH_PREFIX}/lib/*.a"
# libzenohc.so has no SONAME version: the .so is the runtime library.
INSANE_SKIP:${PN} += "dev-so"
INSANE_SKIP:${PN}-dev += "dev-elf"
# The static library keeps the Rust build paths (the zenoh crates are built
# from the work directory). lwrcl links the shared library.
INSANE_SKIP:${PN}-staticdev += "buildpaths"
SYSROOT_DIRS += "${ZENOH_PREFIX}"
