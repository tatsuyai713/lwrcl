SUMMARY = "lwrcl, a lightweight rclcpp-compatible client library (${LWRCL_BACKEND} backend)"
DESCRIPTION = "lwrcl and its ROS 2 message types, built for the \
${LWRCL_BACKEND} backend the way build_all.sh does it: libraries, then \
data_types, then lwrcl, all into ${LWRCL_PREFIX}."
HOMEPAGE = "https://github.com/tatsuyai713/lwrcl"
LICENSE = "Apache-2.0"
LIC_FILES_CHKSUM = "file://LICENSE;md5=e72d60b89629f6e60f8d355e509d1df2"

# Build the lwrcl checkout this layer sits in (see conf/layer.conf). Its
# submodules (data_types/src/*, libraries/src/yaml-cpp) must be checked out.
# externalsrc drops every task's cleandirs that lies inside EXTERNALSRC, so
# that it never wipes the source. With kas's build/ inside this checkout that
# is every cleandir (WORKDIR, B, the SPDX deploy dirs...), and stale output is
# left behind (do_create_recipe_spdx then fails on its own old links). Note
# the cleandirs here, before externalsrc runs, and restore those under TMPDIR
# below, after it.
python () {
    saved = {}
    for v in d.keys():
        dirs = d.getVarFlag(v, 'cleandirs', False)
        if dirs:
            saved[v] = dirs
    for v, dirs in saved.items():
        d.setVarFlag(v, 'lwrcl-cleandirs', dirs)
}
inherit externalsrc cmake
EXTERNALSRC = "${LWRCL_SRC_DIR}"
EXTERNALSRC_BUILD = "${WORKDIR}/build"
# kas builds in build/ inside this checkout, next to the oe-core and bitbake
# clones. externalsrc then misjudges the tree in two ways that make
# "Initialising tasks" checksum every file under build/tmp (hours, plus
# "Unable to get checksum ... SRC_URI entry" warnings):
#  - find_git_dir() drops the git tree hash when TOPDIR (build/) is in the same
#    repository as the source and falls back to "${EXTERNALSRC}/*".
#  - CONFIGURE_FILES ("CMakeLists.txt *.cmake") is searched by walking the tree.
# do_configure does not run (CMake configures in do_compile), and do_compile
# reruns on any change through the git tree hash below, which honours
# .gitignore (build*/, openembedded-core/, bitbake/).
CONFIGURE_FILES = ""

def lwrcl_srctree_hash(d):
    import hashlib, os, shutil, subprocess, tempfile
    s_dir = d.getVar('EXTERNALSRC')
    git_dir = subprocess.check_output(['git', '-C', s_dir, 'rev-parse', '--absolute-git-dir']).decode().strip()
    trees = []
    with tempfile.NamedTemporaryFile(prefix='lwrcl-index') as index:
        env = dict(os.environ, GIT_INDEX_FILE=index.name)
        for top in [s_dir] + [os.path.join(s_dir, line.split()[1]) for line in subprocess.run(
                ['git', 'config', '--file', '.gitmodules', '--get-regexp', 'path'],
                cwd=s_dir, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL).stdout.decode().splitlines()]:
            if not os.path.isdir(top):
                continue
            module_git = subprocess.check_output(['git', '-C', top, 'rev-parse', '--absolute-git-dir']).decode().strip()
            if os.path.exists(os.path.join(module_git, 'index')):
                shutil.copyfile(os.path.join(module_git, 'index'), index.name)
            subprocess.check_output(['git', 'add', '-A', '.'], cwd=top, env=env)
            trees.append(subprocess.check_output(['git', 'write-tree'], cwd=top, env=env).decode())
    stamp = os.path.join(git_dir, 'oe-lwrcl-tree-sha1-%s' % d.getVar('PN'))
    with open(stamp, 'w') as f:
        f.write(hashlib.sha1(''.join(trees).encode()).hexdigest())
    return stamp + ':True'

# Runs after externalsrc's own anonymous function, which set the flags above.
python () {
    d.setVarFlag('do_compile', 'file-checksums', '${@lwrcl_srctree_hash(d)}')
    d.setVarFlag('do_configure', 'file-checksums', '')
    import oe.path, oe.recipeutils
    tmpdir = d.getVar('TMPDIR')
    for v in list(d.keys()):
        saved = d.getVarFlag(v, 'lwrcl-cleandirs', False)
        if not saved:
            continue
        dirs = oe.recipeutils.split_var_value(d.getVarFlag(v, 'cleandirs', False) or '')
        for dir in oe.recipeutils.split_var_value(saved):
            if dir not in dirs and oe.path.is_path_parent(tmpdir, d.expand(dir)):
                dirs.append(dir)
        d.setVarFlag(v, 'cleandirs', ' '.join(dirs))
}
PV = "0.5.0+git"

# Each backend keeps the prefix build_*.sh installs it into, so backends do
# not overwrite each other's message libraries.
LWRCL_PREFIX ?= "/opt/${LWRCL_BACKEND}-libs"

# libraries and data_types install into a private stage that the next step
# builds against, as build_all.sh does with LWRCL_PREFIX.
LWRCL_STAGE = "${WORKDIR}/stage"
LWRCL_STAGE_PREFIX = "${LWRCL_STAGE}${LWRCL_PREFIX}"

# Every prefix lwrcl's CMake reads points into the sysroots. Several default
# to /opt paths (and /opt/iceoryx is probed), which would otherwise reach
# middleware installed on the build host.
LWRCL_DDS_PREFIX ?= "${STAGING_DIR_HOST}${prefix}"
# iceoryx is only used by the Cyclone DDS backend (lwrcl-cyclonedds sets it).
LWRCL_ICEORYX_PREFIX ?= "${STAGING_DIR_HOST}/nonexistent-iceoryx"

# The RUNPATH points at the target's ${LWRCL_PREFIX}/lib. While linking, the
# linker has to find those libraries (needed by liblwrcl.so) in the stage.
LWRCL_RPATH_LINK = "${LWRCL_STAGE_PREFIX}/lib"
LDFLAGS:append = " -Wl,-rpath-link,${@':'.join(d.getVar('LWRCL_RPATH_LINK').split())}"

# Headers come from the stage; map it to the target path in debug info.
DEBUG_PREFIX_MAP_EXTRA:append = " -ffile-prefix-map=${LWRCL_STAGE}="

LWRCL_COMMON_ARGS = " \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX=${LWRCL_PREFIX} \
    -DCMAKE_INSTALL_LIBDIR=lib \
    -DCMAKE_INSTALL_RPATH=${LWRCL_PREFIX}/lib \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
    -DLWRCL_INSTALL_PREFIX=${LWRCL_STAGE_PREFIX} \
    -DICEORYX_PREFIX=${LWRCL_ICEORYX_PREFIX} \
"
LWRCL_LIBRARIES_ARGS = " \
    -DYAML_BUILD_SHARED_LIBS=ON \
    -DYAML_CPP_INSTALL=ON \
    -DYAML_CPP_BUILD_TOOLS=OFF \
    -DYAML_CPP_BUILD_TESTS=OFF \
"
LWRCL_DATA_TYPES_ARGS ?= ""
LWRCL_LWRCL_ARGS = "-DBUILD_FFI=OFF"
# The DDS_BACKEND data_types is configured with (zenoh generates its types
# with the Cyclone DDS tool chain against the standalone CDR library).
LWRCL_DATA_TYPES_BACKEND ?= "${LWRCL_BACKEND}"

do_configure[noexec] = "1"

# One CMake project of the repository: configure, build, install into the stage.
lwrcl_cmake_step() {
    step="$1"; srcdir="$2"; backend="$3"; shift 3
    bbnote "lwrcl: ${step} (${backend})"
    cmake ${OECMAKE_GENERATOR_ARGS} -S "${S}/${srcdir}" -B "${B}/${step}" \
        ${OECMAKE_ARGS} ${LWRCL_COMMON_ARGS} -DDDS_BACKEND="${backend}" "$@" -Wno-dev
    cmake --build "${B}/${step}" -- ${PARALLEL_MAKE}
    DESTDIR="${LWRCL_STAGE}" cmake --install "${B}/${step}"
}

do_compile() {
    rm -rf "${LWRCL_STAGE}"
    lwrcl_cmake_step libraries libraries ${LWRCL_BACKEND} ${LWRCL_LIBRARIES_ARGS}
    lwrcl_cmake_step data_types data_types ${LWRCL_DATA_TYPES_BACKEND} ${LWRCL_DATA_TYPES_ARGS}
    lwrcl_cmake_step lwrcl lwrcl ${LWRCL_BACKEND} ${LWRCL_LWRCL_ARGS}
}
do_compile[cleandirs] = "${B}"

# Fail if anything was compiled or linked against the build host's /opt
# (where lwrcl's install scripts put the middleware) instead of the sysroot.
python lwrcl_check_host_paths() {
    import re, glob
    b = d.getVar('B')
    bad = re.compile(r'(?<![\w/.-])/opt/(fast-dds|fast-dds-gen|cyclonedds|iceoryx|zenoh|vsomeip|autosar-ap)[\w./-]*')
    hits = []
    for f in glob.glob(os.path.join(b, '*', 'compile_commands.json')) + \
             glob.glob(os.path.join(b, '*', '**', 'link.txt'), recursive=True):
        with open(f, errors='replace') as fh:
            for m in bad.finditer(fh.read()):
                hits.append('%s: %s' % (os.path.relpath(f, b), m.group(0)))
    if hits:
        bb.fatal('lwrcl was built against the build host\'s /opt:\n  ' + '\n  '.join(sorted(set(hits))[:20]))
}
do_compile[postfuncs] += "lwrcl_check_host_paths"

do_install() {
    install -d ${D}
    cp -R --no-preserve=ownership ${LWRCL_STAGE}/. ${D}/
}

SYSROOT_DIRS += "${LWRCL_PREFIX}"

FILES:${PN} = " \
    ${LWRCL_PREFIX}/lib/lib*.so.* \
    ${LWRCL_PREFIX}/lib/lib*.so \
    ${LWRCL_PREFIX}/bin \
    ${LWRCL_PREFIX}/share \
    ${LWRCL_PREFIX}/etc \
"
FILES:${PN}-dev = " \
    ${LWRCL_PREFIX}/include \
    ${LWRCL_PREFIX}/lib/cmake \
    ${LWRCL_PREFIX}/lib/pkgconfig \
    ${LWRCL_PREFIX}/share/cmake \
    ${LWRCL_PREFIX}/share/*/cmake \
"
FILES:${PN}-staticdev = "${LWRCL_PREFIX}/lib/*.a"
# The message libraries are unversioned .so files loaded by name.
INSANE_SKIP:${PN} += "dev-so"
