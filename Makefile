#CXX_OPT=-march=x86-64-v2 -mtune=znver3 -flto -O2 -fprofile-arcs -ftest-coverage -fprofile-dir=/home/dv/src/my/openspaceprogram/data/pgo -fprofile-generate=/home/dv/src/my/openspaceprogram/data/pgo
#LD_OPT=-O2 -flto -fprofile-arcs
#SANITIZE=-g3 -fsanitize=address -fsanitize=leak -fsanitize=undefined

# LTO: `make clean` required after toggling LTO on/off (and after a compiler
# upgrade: re-run bootstrap.sh). Changing -flto=N needs no clean.
LTO=-flto=$(shell nproc)

# -march ISA / -mtune schedule. Must match bootstrap.sh. Changing either
# needs `make clean` + a bootstrap re-run (make doesn't track flags).
MARCH ?= x86-64-v2
MTUNE ?= znver3
ARCH = $(if $(MARCH),-march=$(MARCH)) $(if $(MTUNE),-mtune=$(MTUNE))

# PGO: PGO=gen (instrument) -> run the game -> PGO=use (optimize). Profiles
# in tmp/pgo (survives clean). `make clean` between phases and after big
# code changes ("no data for counter" = repeat the run).
PGO ?=
ifeq ($(PGO),gen)
PGOFLAGS = -fprofile-generate -fprofile-dir=$(CURDIR)/tmp/pgo
else
ifeq ($(PGO),use)
PGOFLAGS = -fprofile-use -fprofile-dir=$(CURDIR)/tmp/pgo
endif
endif

# Dead-code + symbol-table trim (gc-sections, hidden visibility, as-needed).
SECT=-ffunction-sections -fdata-sections -fvisibility=hidden
LDFLAGS=-Wl,--gc-sections -Wl,--as-needed

# OS: linux | windows (mingw-w64 cross). Must match bootstrap.sh's OS.
OS ?= linux
ifeq ($(OS),windows)
CXX= x86_64-w64-mingw32-g++
else
CXX= g++
endif
# -MMD -MP: .d files (header changes must rebuild, else stale layout).
# MWROOT/assimp/include first (cmake config.h). GLEW_STATIC (static, not
# dllimport). -Wno-deprecated-enum-enum-conversion (implot, GCC).
# IMGUI_ENABLE_TEST_ENGINE: turns imgui's IMGUI_TEST_ENGINE_ITEM_ADD /
# _ITEM_INFO macros into real calls, which src/uiinput.cpp implements to
# register every drawn widget's label + rect (--ui-click / --ui-list).
# Inert unless ctx->TestEngineHookItems is set. Changing this needs a clean:
# make does not track compiler flags.
CXXFLAGS=$(CFGFLAGS) -MMD -MP $(CFGLTO) $(SECT) $(ARCH) $(PGOFLAGS) $(CXX_OPT) -Wall -Wextra -Wpedantic -Wno-unused-parameter -Wno-deprecated-enum-enum-conversion -std=c++20 -DGLEW_STATIC -DIMGUI_ENABLE_TEST_ENGINE -I./middleware/glm/ -I./middleware/bullet3/src -I./middleware/imgui/ -I./middleware/ -I$(MWROOT)/assimp/include/ -I./middleware/assimp/include/ -I./middleware/sdl3/include -I./middleware/sdl3-image/include -I./middleware/sdl-mixer/include -I./middleware/glew/include

LINKER=$(CXX) $(CFGFLAGS) $(LD_OPT) -o
LDLIBS=$(GL_LIBS) $(ASSIMP_LIB)

# Default -j$(nproc); $(shell) so make 4.4 expands it (bare -j = unlimited).
MAKEFLAGS += -j$(shell nproc)

# imgui (pinned submodule). Objects follow $(OBJDIR); recursive = so a
# command-line OBJDIR= wins.
IMGUI_DIR=./middleware/imgui
IMGUI_OBJS=$(OBJDIR)/imgui/imgui.o $(OBJDIR)/imgui/imgui_draw.o $(OBJDIR)/imgui/imgui_widgets.o $(OBJDIR)/imgui/imgui_tables.o $(OBJDIR)/imgui/imgui_impl_sdl3.o $(OBJDIR)/imgui/imgui_impl_opengl3.o
# implot (pinned submodule): two TUs through the imgui renderer.
IMPLLOT_DIR=./middleware/implot
IMPLLOT_OBJS=$(OBJDIR)/implot/implot.o $(OBJDIR)/implot/implot_items.o
# assimp (pinned, static cmake; -DBUILD_SHARED_LIBS=OFF). No -lz needed.
# ASSIMP_A = archive for relink prereqs.
ASSIMP_A=$(MWROOT)/assimp/lib/libassimp.a
ASSIMP_LIB=$(ASSIMP_A)
# SDL3 + SDL_image + GLEW (vendored, static via bootstrap.sh).
SDL3_A=$(MWROOT)/sdl3/libSDL3.a
SDLIMG_A=$(MWROOT)/sdl3-image/libSDL3_image.a
# SDL3_mixer (WAV + stb_vorbis). Links BEFORE SDL3 (dependents first).
SDLMIXER_A=$(MWROOT)/sdl-mixer/libSDL3_mixer.a
# libpng/zlib from sdl3-image's nested submodules (no system packages).
PNG_A=$(MWROOT)/sdl3-image/external/libpng-build/libpng16.a
# zlib/GLEW static target names differ per-OS.
ifeq ($(OS),windows)
ZLIB_A=$(MWROOT)/sdl3-image/external/zlib-build/libzlibstatic.a
GLEW_A=$(MWROOT)/glew/lib/libglew32.a
else
ZLIB_A=$(MWROOT)/sdl3-image/external/zlib-build/libz.a
GLEW_A=$(MWROOT)/glew/lib/libGLEW.a
endif
# Per-OS SDL3 system closure (see bootstrap.sh's SDL3_DRIVERS).
ifeq ($(OS),windows)
SDL3_SYS=-lopengl32 -lwinmm -lversion -luser32 -lgdi32 -ladvapi32 -lshell32 -lole32 -luuid -limm32 -lsetupapi
else
SDL3_SYS=-lX11 -lXext -lXcursor -lXi -lXfixes -lXrandr -lXss -lasound -lpulse -ldl -lm -lpthread
endif
# Static link order: dependents before dependencies.
ifeq ($(OS),windows)
GL_LIBS=$(SDLIMG_A) $(SDLMIXER_A) $(SDL3_A) $(GLEW_A) $(PNG_A) $(ZLIB_A) $(SDL3_SYS)
else
GL_LIBS=$(SDLIMG_A) $(SDLMIXER_A) $(SDL3_A) $(GLEW_A) -lGL $(PNG_A) $(ZLIB_A) $(SDL3_SYS)
endif
# bullet3 archives: per-component src/<Lib>/ on linux, lib/ on windows.
# Only the three we actually pull from (#992). cmake builds ten components and the
# rest were dead weight on every link: nm over our objects plus every test object
# finds no undefined symbol in BulletSoftBody, Bullet3OpenCL_clew,
# Bullet3Collision/Dynamics/Geometry, Bullet2FileLoader or BulletInverseDynamics --
# nothing of ours mentions btSoftBody, a multibody, the .bullet loader, inverse
# dynamics or b3*. (Bullet3Common's only consumer is BulletInverseDynamics, so the
# pair dies together.) ~12 MB of the ~25 MB of bullet archives, and these members
# are LTO bytecode, so the dead ones cost resolution/LTO-reading work in every test
# link and in TBASE (#663) while contributing zero code: the game binary is
# byte-identical with and without them, since an archive only yields members that
# resolve an undefined symbol and --gc-sections was already trimming.
# It also removes all 6 -Wodr lines `make test` used to print, and the ld
# nolto-rel note: bullet defines file-local structs of the same name in the
# Bullet2 and Bullet3 families (BroadphaseRayTester, BroadphaseAabbTester) and GCC
# compares them by name -- it could only do that with the dead family in hand.
# If a feature wants one back, add it HERE, keeping dependents before dependencies
# (Dynamics -> Collision -> LinearMath): soft bodies -> libBulletSoftBody;
# .bullet loading -> libBullet2FileLoader. Re-derive the dead list with nm -- it is
# a property of our code, not of bullet.
ifeq ($(OS),windows)
BULLET3_OBJS=$(MWROOT)/bullet3/lib/libBulletDynamics.a $(MWROOT)/bullet3/lib/libBulletCollision.a $(MWROOT)/bullet3/lib/libLinearMath.a
else
BULLET3_OBJS=$(MWROOT)/bullet3/src/BulletDynamics/libBulletDynamics.a $(MWROOT)/bullet3/src/BulletCollision/libBulletCollision.a $(MWROOT)/bullet3/src/LinearMath/libLinearMath.a
endif

# windows: fully static exe (no runtime DLLs).
# --stack=8M: mingw's 1 MB default main-thread reserve is not enough. The exe
# died inside ___chkstk_ms (GCC's dynamic-stack-allocation probe) before it
# could print --version, while the same code runs on Linux's 8 MB default;
# 8388608 matches Linux and the four wine e2e cases go from 120 s timeouts to
# 4/4 PASS. The frame that needs it is still unidentified: -Wframe-larger-than=4096
# over our TUs is clean, so it is a VLA/alloca-sized frame or one inside the
# cmake-built middleware (which never sees our warning flags).
# -mwindows: PE subsystem WINDOWS, so double-clicking osp.exe does not open a
# console window behind the game. The entry becomes WinMainCRTStartup, and its
# __tmainCRTStartup calls plain main(argc, argv) -- the link needs no WinMain.
# Wine hands the exe the piped std handles whatever the subsystem is, so the
# e2e stdout capture is unchanged; the reattach in console.cpp matters on a
# real Windows box, where a GUI-subsystem process starts with dead handles.
ifeq ($(OS),windows)
STATIC_LD=-static -mwindows -Wl,--stack=8388608
else
STATIC_LD=
endif

# windows: shell icon + version info embedded in the exe (release/osp.rc).
# SDL3 registers the window class with the first RT_GROUP_ICON it finds, so
# this also drives the taskbar / Alt-Tab icon. RES_OBJ is empty on linux.
ifeq ($(OS),windows)
WINDRES=x86_64-w64-mingw32-windres
RES_OBJ=$(OBJDIR)/osp_res.o
# VERSIONINFO's numeric fields want N,N,N: the leading vN.N(.N) of the version
# string, zero-padded. A version with no such prefix yields 0.0.0 there while
# the string fields still carry the whole version. Recursive on purpose -- a
# `:=` would read src/version.h before the `version` target refreshes it.
VER_NUM=$(shell sed -n 's/^\#define VERSION "v\{0,1\}\([0-9]\+\)\.\([0-9]\+\)\(\.\([0-9]\+\)\)\?.*/\1 \2 \4/p' $(SRCDIR)/version.h 2>/dev/null)
VER=$(if $(VER_NUM),$(VER_NUM),0) 0 0 0
WINDRESFLAGS=-DVER_MAJ=$(word 1,$(VER)) -DVER_MIN=$(word 2,$(VER)) -DVER_PATCH=$(word 3,$(VER))
else
RES_OBJ=
endif

# -Wno-lto-type-mismatch: SDL2 EGL API vs EGL impl, only visible under LTO.
LFLAGS=$(CFGLTO) $(ARCH) $(PGOFLAGS) $(LDFLAGS) $(STATIC_LD) -Wall -Wno-lto-type-mismatch $(LDLIBS) $(IMGUI_LIBS) $(BULLET3_OBJS)

# build/<os>-<march>-<mtune>/<config>/: one tree per combo (no shared/stale
# LTO bytecode). Tokens: x86-64-v2 -> v2, (empty) -> base; MTUNE or untuned.
BUILDROOT=build
OSTOK=$(OS)
MARCH_TOK=$(if $(MARCH),$(subst x86-64-,,$(MARCH)),base)
MTUNE_TOK=$(if $(MTUNE),$(MTUNE),untuned)
CONFIG ?= release
ARCHDIR=$(BUILDROOT)/$(OSTOK)-$(MARCH_TOK)-$(MTUNE_TOK)
SRCDIR=src
OBJDIR=$(ARCHDIR)/$(CONFIG)/obj
BINDIR=$(ARCHDIR)/$(CONFIG)
# Unit tests: one shared -O2 build at the baseline ISA.
TESTDIR=$(ARCHDIR)/tests
# cmake middleware (bootstrap.sh) lives under $(MWROOT) at the (os,arch) level.
MWROOT=$(ARCHDIR)/middleware
# Sanitizer binaries keep a suffix in the name.
ifeq ($(CONFIG),asan)
TARGET=osp_asan
else ifeq ($(CONFIG),tsan)
TARGET=osp_tsan
else ifeq ($(CONFIG),prof)
TARGET=osp_prof
else
TARGET=osp
endif
# windows artifacts are .exe
ifeq ($(OS),windows)
TARGET:=$(TARGET).exe
endif
# Per-config flags: release O2+LTO; debug O0 -g3 no LTO; prof O2 -g3 no LTO;
# asan/tsan O2+LTO + sanitizer (also on the link line -- LTO finalizes at the
# link).
ifeq ($(CONFIG),debug)
CFGFLAGS=-O0 -g3
CFGLTO=
else ifeq ($(CONFIG),prof)
# Heap/CPU profilers (heaptrack, perf). Real -O2 codegen, full DWARF, and no
# LTO: LTO inlines the intermediate frames, so an allocation gets blamed on
# whatever survived at the top of the TU instead of the code that asked for it.
CFGFLAGS=-O2 -g3
CFGLTO=
else ifeq ($(CONFIG),asan)
ifeq ($(OS),windows)
# mingw has no LeakSanitizer runtime.
CFGFLAGS=-O2 -g3 -fsanitize=address,undefined
else
CFGFLAGS=-O2 -g3 -fsanitize=address,leak,undefined
endif
CFGLTO=$(LTO)
else ifeq ($(CONFIG),tsan)
CFGFLAGS=-O2 -g3 -fsanitize=thread,undefined
CFGLTO=$(LTO)
else
CFGFLAGS=-O2
CFGLTO=$(LTO)
endif

SOURCES := $(wildcard $(SRCDIR)/*.cpp)
INCLUDES := $(wildcard $(SRCDIR)/*.h)
OBJECTS  := $(SOURCES:$(SRCDIR)/%.cpp=$(OBJDIR)/%.o)
# Header deps from -MMD (-included below).
DEPS     := $(OBJECTS:.o=.d) $(IMGUI_OBJS:.o=.d) $(IMPLLOT_OBJS:.o=.d)
rm = rm -f

# Build this config's binary, then (linux) point ./osp at it. Phony so the
# symlink always tracks the last `make`. Windows leaves ./osp alone.
# prof is the exception: a profiler build must be named and pathed explicitly,
# else a `make prof` leaves ./osp -- and every e2e run that uses it -- pointing
# at a non-LTO binary.
.PHONY: all
all: $(BINDIR)/$(TARGET)
ifeq ($(OS),windows)
	@echo "run: wine $(BINDIR)/$(TARGET)"
else ifeq ($(CONFIG),prof)
	@echo "run: $(BINDIR)/$(TARGET)  (left ./osp alone)"
else
	ln -sfn $(BINDIR)/$(TARGET) osp
endif

# The name people type when they mean "build the game". Without a rule here, make
# resolves `osp` to the SYMLINK at the repo root, finds no prerequisites, and answers
# "Nothing to be done for 'osp'" -- a clean-looking no-op that leaves the binary behind
# its own timestamp, so every e2e run after it weighs the previous build (measured
# 2026_11_20: a fixed src tree, `make osp` green, ./osp unchanged, case still red).
# Going through `all` keeps the symlink rule, including its prof/Windows exceptions.
.PHONY: osp
osp: all

# Compilation database for editors / clang-tidy (compile_commands.json).
# `bear -- make` on a WARM tree writes an EMPTY database -- bear only records
# the compiles that actually happen, and an up-to-date tree compiles nothing.
# -B forces every TU through the compiler (a full recompile, ~40s here), so
# the database is always complete.
.PHONY: compdb
compdb:
	bear -- $(MAKE) -B

# The flags a src TU actually gets, on one line. utils/iwyu.py reads this rather
# than keeping a copy, so a -I/-march change cannot drift the two apart.
.PHONY: print-cxxflags
print-cxxflags:
	@echo $(CXXFLAGS)

# Include-graph tools (#1461, #1467). incgraph reads the -MMD .d files this build
# already writes; iwyu pays a parse per TU, so it takes files and stays out of
# the lint fast lane, which by design compiles nothing (utils/ci_lint.py).
INCGRAPH_ARGS ?= edges
IWYU_ARGS ?=
.PHONY: incgraph incbudget iwyu
incgraph:
	python3 utils/incgraph.py $(INCGRAPH_ARGS)
# Ratchet (#1467): fails when a header's blast radius grew past docs/include-budget.json.
# Needs a build, so it is opt-in, not part of lint (which compiles nothing).
incbudget:
	python3 utils/incgraph.py budget $(INCBUDGET_ARGS)
iwyu:
	python3 utils/iwyu.py $(IWYU_ARGS)

# Middleware .a files are prereqs (built by bootstrap.sh, not this make) so a
# rebuilt lib forces a relink. Missing .a before bootstrap = a clear error.
$(BINDIR)/$(TARGET): $(OBJECTS) $(IMGUI_OBJS) $(IMPLLOT_OBJS) $(RES_OBJ) $(ASSIMP_A) $(SDL3_A) $(SDLIMG_A) $(SDLMIXER_A) $(GLEW_A) $(BULLET3_OBJS)
	$(LINKER) $@ $(IMGUI_OBJS) $(IMPLLOT_OBJS) $(OBJECTS) $(RES_OBJ) $(LFLAGS)

$(OBJECTS): $(OBJDIR)/%.o : $(SRCDIR)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

# The exe's icon/version resources (windows only). src/version.h hangs off the
# phony `version` probe, so this re-windres whenever the describe string moves --
# cheap, and it keeps the VERSIONINFO strings in step with the binary. Not on
# every windows build: a phony grandparent forces the header's recipe, and an
# unchanged string leaves this object alone.
ifeq ($(OS),windows)
$(RES_OBJ): release/osp.rc $(SRCDIR)/version.h release/openspaceprogram.ico
	@mkdir -p $(dir $@)
	$(WINDRES) $(WINDRESFLAGS) -i $< -o $@
endif

# Embed the build version in src/version.h. Three files include it: src/cli.cpp,
# src/gameui.cpp, tests/test_cli.cpp. VERSION=1.0 overrides.
#
# The version is "<base>-<commits from the root>-g<sha>", e.g. v0.0.1-1937-g2926de54.
# <base> is the nearest reachable v*.* tag, or v0.0.1 when the clone has none (a
# fresh GitHub checkout before its tags arrive). Cutting a release is
# `git tag v0.1.0 && git push --tags`; no number is maintained by hand. The count
# runs from the root rather than from the tag, so a clone that lags on tags
# differs only in the base, and a .deb never gets a version dpkg rejects for not
# starting with a digit. -dirty marks uncommitted tracked changes, matching git
# describe's suffix.
#
# `version` is a phony probe (it always runs, so the header is re-checked every
# build), and the WRITE lives in src/version.h's own recipe. That placement is the
# whole point (#532): when the write sits only in the phony prerequisite's recipe,
# make has already stat'ed the header it is about to overwrite, so this run's
# dependents compare against the old timestamp and catch up a build later. That
# one-build skew put a new VERSION in test_cli.o and an old one in cli.o -- two
# copies inside one test binary, and test_cli.cpp:40 compares them (it drives
# parse_cli in-process, it does not spawn ./osp). tmp/maketest_526b.log: the header
# rewritten at line 24, the run's only compile is tests/test_cli.cpp at 25, the
# assert fires at 414. With the write in the header's own recipe the dependents
# rebuild in the bump run itself, serial and under -j (both objects that hold
# VERSION are listed below explicitly; the .d-derived ones catch up the same way).
#
# Guards: never write an empty string over a good one (git missing, an unreadable
# repo, or a bare `make VERSION=`), write via a temp name so a concurrent compiler
# never sees a truncated header, and fail loudly rather than silently if there is
# nothing to write and no header to keep.
VERSION_REFRESH = VERSION_STRING="$(VERSION)"; \
  if [ -z "$$VERSION_STRING" ] && [ -e "./.git" ]; then \
    BASE=$$(git describe --tags --abbrev=0 --match "v*.*" 2>/dev/null || echo v0.0.1); \
    N=$$(git rev-list --count HEAD 2>/dev/null); \
    SHA=$$(git rev-parse --short=8 HEAD 2>/dev/null); \
    if [ -n "$$N" ] && [ -n "$$SHA" ]; then \
      VERSION_STRING="$$BASE-$$N-g$$SHA"; \
      [ -z "$$(git status --porcelain --untracked-files=no 2>/dev/null)" ] || VERSION_STRING="$$VERSION_STRING-dirty"; \
    fi ; \
  fi ; \
  [ -e "src/version.h" ] && OLDVERSION=$$(grep VERSION src/version.h|cut -d '"' -f2) ; \
  if [ -z "$$VERSION_STRING" ] && [ ! -e src/version.h ]; then echo "version: no git and no src/version.h -- pass VERSION=x.y.z" >&2 ; exit 1 ; fi ; \
  if [ -n "$$VERSION_STRING" ] && [ "x$$VERSION_STRING" != "x$$OLDVERSION" ]; then echo "\#define VERSION \"$$VERSION_STRING\"" > src/version.h.tmp && mv -f src/version.h.tmp src/version.h && echo "version: $$VERSION_STRING" >&2 ; fi

.PHONY: version
version:
	@$(VERSION_REFRESH)

# The write lives here, not only in `version` (see above). `make version` runs the
# body a second time; it is a no-op the second time round, and a few git calls
# (~50 ms) against a build that costs minutes.
src/version.h: version
	@$(VERSION_REFRESH)

$(OBJDIR)/gameui.o $(OBJDIR)/cli.o: src/version.h

# imgui / implot pattern rules (order-insensitive: two stems share imgui/).
$(OBJDIR)/imgui/%.o: $(IMGUI_DIR)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(OBJDIR)/imgui/%.o: $(IMGUI_DIR)/backends/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(OBJDIR)/implot/%.o: $(IMPLLOT_DIR)/%.cpp
	@mkdir -p $(dir $@)
	$(CXX) $(CXXFLAGS) -c $< -o $@

# Unit tests: per-binary file targets (parallel, skip-fresh); `test` runs all.
# $(TESTDIR)/obj/ is machine-code (never mix with the game's LTO objects);
# heavy tests link the prelinked tier (TBASE) rather than the archives. src/
# pattern rule must precede tests/.
# After deleting a test source, `make clean` (stale .o is otherwise reused).

# TCC carries the imgui define: src TUs compiled here include
# imgui_internal.h, whose status-flag enum changes with it.
# The warning set matches the game build (#994). Before this, `make test` compiled
# every src/ and tests/ TU with NO warning flags at all, so the suite that runs on
# every change was the one build that saw none -- and #715's "write dev_only on
# every row" arm (a -Wmissing-field-initializers hint) could only ever fire on a
# local `make`. Cost to get here: 8 warnings across 65 test files (six -Wcomment
# from g++ recipes ending in a trailing backslash -- in a // comment that splices
# the NEXT line in, so a recipe could silently stop matching the code it documents;
# those are now inside /* */ blocks, and test_orient's recipe was listing archives
# #992 dropped -- plus two dead variables that had no check behind them).
# make does not track flags, so flipping this needs: touch tests/*.cpp src/*.cpp
TCC   = -O2 -std=c++20 -DGLEW_STATIC -DIMGUI_ENABLE_TEST_ENGINE -Wall -Wextra -Wpedantic -Wno-unused-parameter -Wno-deprecated-enum-enum-conversion
TINC  = -I./src -I./middleware/glm/ -I./middleware/bullet3/src \
        -I./middleware/imgui/ -I./middleware/ -I$(MWROOT)/assimp/include/ -I./middleware/assimp/include/ \
        -I./middleware/sdl3/include -I./middleware/sdl3-image/include -I./middleware/sdl-mixer/include -I./middleware/glew/include
TLIBS = $(BULLET3_OBJS) $(GL_LIBS) $(ASSIMP_LIB)
# The middleware archives are LTO-IRC -- bootstrap.sh builds them with -flto, so
# their members are GIMPLE, not code: assimp 7.6k, SDL3 10.9k, BulletDynamics
# 3.2k .gnu.lto_* sections. Any link that resolves a symbol out of them runs the
# whole LTO codegen pass, and it does so whether or not we ask for $(LTO) (the
# flag changes nothing -- measured 45 s with it, 43 s without). Nineteen test
# binaries each paid ~45 s for the same bytecode, which is most of what a header
# edit costs in `make test` (#663).
# TARCH is those archives split out so they can be codegen'd ONCE into TBASE,
# and TSYS is the rest of TLIBS -- the system libraries the final link still
# needs. -lGL only on linux: GL_LIBS spells it there, while windows gets
# -lopengl32 inside SDL3_SYS.
TARCH = $(BULLET3_OBJS) $(SDLIMG_A) $(SDLMIXER_A) $(SDL3_A) $(GLEW_A) $(PNG_A) $(ZLIB_A) $(ASSIMP_A)
TSYS  = $(if $(filter windows,$(OS)),,-lGL) $(SDL3_SYS)
# Real-Bullet tests share these TUs. part.o is here because build_ship mints
# every part through make_part, and keys.o because Kerbal::armInput takes the
# tick's SlotProbe, whose held() lives there. staging.o since #948: Vehicle::stagedRows()
# answers the flight delta-v readout with the VAB's burn model, so vehicle.o now has an
# undefined reference into it -- and a test that links vehicle.o must link the model too.
# fuelgraph.o since #965: the drain-layer walk left staging.cpp and both sides call it,
# so vehicle.o and staging.o both need it. scenario.o since #1685 P3: vehicle.o's spawn
# path resolves a scenario by name, and the table now lives in scenario.cpp.
TCOMMON_OBJS = $(TESTDIR)/obj/physics.o $(TESTDIR)/obj/body.o $(TESTDIR)/obj/vehicle.o \
               $(TESTDIR)/obj/eva.o $(TESTDIR)/obj/crew.o $(TESTDIR)/obj/inventory.o \
               $(TESTDIR)/obj/part.o $(TESTDIR)/obj/shipdef.o $(TESTDIR)/obj/frame.o \
               $(TESTDIR)/obj/staging.o $(TESTDIR)/obj/fuelgraph.o $(TESTDIR)/obj/scenario.o \
               $(TESTDIR)/obj/terrain.o \
               $(TESTDIR)/obj/shader.o $(TESTDIR)/obj/camera.o $(TESTDIR)/obj/mesh.o \
               $(TESTDIR)/obj/texture.o $(TESTDIR)/obj/gldebug.o $(TESTDIR)/obj/buildings.o \
               $(TESTDIR)/obj/keys.o

# The shared tier, codegen'd once: -r keeps the result relocatable so every test
# binary can link it, and --whole-archive is what makes it COMPLETE -- a test TU
# that calls btBoxShape directly must find it even though nothing in TCOMMON does
# (without --whole-archive the archives contribute only what TCOMMON references,
# and the test links fail). Measured on this box: 33 s for the tier, 0.5 s per
# test link, and -ffunction-sections here plus --gc-sections there keeps the
# binaries the size they were (5.8 MB), instead of inheriting all 18 MB of tier.
# -Wno-odr: bullet3 declares GIM_CONTACT twice and the copies disagree only in
# signedness (btContactProcessingStructs.h:47 `int m_feature1` vs gim_contact.h:64
# `GUINT`, a #define for unsigned int in gim_math.h:40) -- same size, same offsets,
# and those fields are Gimpact face indices that never meet a sentinel comparison.
# It only surfaces HERE, because this is where the two TUs' copies get compared
# (#1000; still present in bullet3 3.25, the newest release). Not our ODR bug, so
# silencing it keeps the #991/#994 promise that a warning means something.
# What is NOT silenced: `ld.bfd: warning: incremental linking of LTO and non-LTO
# objects; using -flinker-output=nolto-rel`. That one is inherent -- the archives
# are LTO bytecode and the tier TUs are deliberately not (see the note above). The
# two ways to shut it up were both measured and both rejected: -Wl,--no-warnings
# hides linker ERRORS too (binutils' own wording: "Do not display any warning or
# error messages"), and passing -flinker-output=nolto-rel to the driver changes
# codegen -- btConeTwistConstraint calcAngleInfo2/getInfo2NonVirtual/
# solveConstraintObsolete grew 208/34/500 bytes, tier 18,311,760 -> 18,316,440.
# So one known line remains here; a NEW warning still stands out.
TBASE = $(TESTDIR)/obj/tbase.o
$(TBASE): $(TCOMMON_OBJS) $(TARCH)
	@mkdir -p $(TESTDIR)/obj
	$(CXX) -O2 $(LTO) -Wno-odr -ffunction-sections -fdata-sections -r -o $@ $(TCOMMON_OBJS) -Wl,--whole-archive $(TARCH) -Wl,--no-whole-archive

$(TESTDIR)/obj/%.o: src/%.cpp
	@mkdir -p $(TESTDIR)/obj
	$(CXX) $(TCC) -MMD -MP $(TINC) -c $< -o $@

$(TESTDIR)/obj/%.o: tests/%.cpp
	@mkdir -p $(TESTDIR)/obj
	$(CXX) $(TCC) -MMD -MP $(TINC) -c $< -o $@

$(TESTDIR)/test_frames: $(TESTDIR)/obj/test_frames.o $(TESTDIR)/obj/frame.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_spawn: $(TESTDIR)/obj/test_spawn.o $(TESTDIR)/obj/frame.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_attitude: $(TESTDIR)/obj/test_attitude.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_slew3d: $(TESTDIR)/obj/test_slew3d.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_gimbal: $(TESTDIR)/obj/test_gimbal.o
	$(CXX) -o $@ $^

# Actuator allocation: #576's wheel axis and the solver #426's fin ring will
# reuse. Pure math, so no Bullet and no GL -- the same shape as test_gimbal.
$(TESTDIR)/test_actuators: $(TESTDIR)/obj/test_actuators.o
	$(CXX) -o $@ $^

# The loader's uniform-name scan (#1611): text over shader source, no GL and no res/, so the
# same link shape as the pure-math tests above.
$(TESTDIR)/test_glslname: $(TESTDIR)/obj/test_glslname.o
	$(CXX) -o $@ $^

# --look-hist's band law (#1506): arithmetic over a byte buffer, no GL and no res/,
# so the same link shape as the pure-math tests above.
$(TESTDIR)/test_lookhist: $(TESTDIR)/obj/test_lookhist.o
	$(CXX) -o $@ $^

# water.glsl's wavevector rules (#1706): text over a shader source, no GL, but it does
# read res/, so it runs from the repo root like the other res/ readers.
$(TESTDIR)/test_wavesource: $(TESTDIR)/obj/test_wavesource.o
	$(CXX) -o $@ $^

# one shared sky law (#1715): text over three shader sources, same shape as above.
$(TESTDIR)/test_skylaw: $(TESTDIR)/obj/test_skylaw.o
	$(CXX) -o $@ $^

# parts share terrain's sky/haze/murk laws (#1770): text over the shader sources.
$(TESTDIR)/test_partslaw: $(TESTDIR)/obj/test_partslaw.o
	$(CXX) -o $@ $^

# wheel.h: the landing-gear ground law. Pure math -- no Bullet, no GL.
$(TESTDIR)/test_wheels: $(TESTDIR)/obj/test_wheels.o
	$(CXX) -o $@ $^

# water.h: buoyancy, water drag and the splashdown policy. Pure math -- no
# Bullet, no GL (the same shape as test_wheels).
$(TESTDIR)/test_water: $(TESTDIR)/obj/test_water.o
	$(CXX) -o $@ $^

# buildingorbit.h: the orbital-building pose/attitude math. Pure math -- no
# Bullet, no GL (the same shape as test_wheels).
$(TESTDIR)/test_buildingorbit: $(TESTDIR)/obj/test_buildingorbit.o
	$(CXX) -o $@ $^

# buildingair.h: the air-relative (balloon platform) drift/pose math. Pure
# math -- no Bullet, no GL (the same shape as test_buildingorbit).
$(TESTDIR)/test_buildingair: $(TESTDIR)/obj/test_buildingair.o
	$(CXX) -o $@ $^

# worldstamp.h: the world-generation stamp (#1685 P0). Pure data -- no Bullet,
# no GL (the same shape as test_buildingair).
$(TESTDIR)/test_worldstamp: $(TESTDIR)/obj/test_worldstamp.o
	$(CXX) -o $@ $^

# consumables.h: the fuel/consumables-slice canonical hash (#1685 P1 M2b, P2's
# first slice). Pure over ResourceContent -- no Bullet, no GL; it does pull in
# nlohmann (header-only) to round-trip the save's positional fuel array.
$(TESTDIR)/test_statehash: $(TESTDIR)/obj/test_statehash.o
	$(CXX) -o $@ $^

# pose.h: the pose-slice canonical hash (#1685 P2, the second slice). Pure over
# SavePose -- no Bullet, no GL; it pulls in save.h for the envelope's JSON text
# format (savePoseToJson/FromJson) and nlohmann to round-trip it.
$(TESTDIR)/test_posehash: $(TESTDIR)/obj/test_posehash.o
	$(CXX) -o $@ $^

# orders.h: the control-orders-slice canonical hash (#1685 P2, the third slice).
# Pure over SavedOrders -- no Bullet, no GL; it pulls in nlohmann to round-trip the
# orders' flat JSON keys.
$(TESTDIR)/test_ordershash: $(TESTDIR)/obj/test_ordershash.o
	$(CXX) -o $@ $^

# stagestate.h: the staging-slice canonical hash (#1685 P2, the fourth slice).
# Pure over SavedStages -- no Bullet, no GL; it pulls in nlohmann to round-trip the
# counters' flat JSON keys.
$(TESTDIR)/test_stagestatehash: $(TESTDIR)/obj/test_stagestatehash.o
	$(CXX) -o $@ $^

# spawn_bed.h: the bed's pure orientation geometry (#1685 P3). test_spawn_bed compiles
# against the header alone: the geometry runs headless, and a Game type used inside it
# reddens that TU. No TBASE -- the geometry is header-inline. See tests/test_spawn_bed.cpp.
$(TESTDIR)/test_spawn_bed: $(TESTDIR)/obj/test_spawn_bed.o
	$(CXX) -o $@ $^

# scenario.h/.cpp: the spawn scenario's data + pure lookups (#1685 P3). test_scenario
# links scenario.o (the table + accessors) but not vehicle.h/Bullet -- the table is pure
# over ScenarioDef. bed_refusal is not tested here (it needs a TerrainBody + dragAtm).
$(TESTDIR)/test_scenario: $(TESTDIR)/obj/test_scenario.o $(TESTDIR)/obj/scenario.o
	$(CXX) -o $@ $^

# fleetConsumablesHash (vehicle.cpp): the fleet composition rule (#1685 M2b) --
# epoch once then mixContent per part, in fleet order; the determinism run drifts
# both runs together so it cannot see this. Links TBASE for the function + teardown.
$(TESTDIR)/test_fleethash: $(TESTDIR)/obj/test_fleethash.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# angmath.h: the one acos(clamp) spelling, and the NaN law that makes a shared
# spelling worth having (#622). Pure math again -- no Bullet, no GL.
$(TESTDIR)/test_angmath: $(TESTDIR)/obj/test_angmath.o
	$(CXX) -o $@ $^

# inlinevec.h: the small-buffer storage #668 gives the attitude authority rows, so
# that rebuilding them per substep costs nothing. Container only (it borrows
# ActuatorRow from actuators.h to stay honest about the type it was built for) --
# no Bullet, no GL.
$(TESTDIR)/test_inlinevec: $(TESTDIR)/obj/test_inlinevec.o
	$(CXX) -o $@ $^

# recorder.h: the flight trace's row grammar (#662). The header's channel list
# and the rows' keys are one list in one order, and the dash rules are
# --drag-log's. Pure formatting -- no Bullet, no GL.
$(TESTDIR)/test_recorder: $(TESTDIR)/obj/test_recorder.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_rcs: $(TESTDIR)/obj/test_rcs.o
	$(CXX) -o $@ $^

# Links the real physics chain (Bullet + GL).
$(TESTDIR)/test_thrust: $(TESTDIR)/obj/test_thrust.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# The ascent law is pure, but flyAscent() reaches the ship, so this links the
# same chain the thrust tests do -- plus guidance.o itself.
$(TESTDIR)/test_guidance: $(TESTDIR)/obj/test_guidance.o $(TESTDIR)/obj/guidance.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

$(TESTDIR)/test_fuel: $(TESTDIR)/obj/test_fuel.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

$(TESTDIR)/test_power: $(TESTDIR)/obj/test_power.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# The headless sim kernel (#1685 P1): steps a parked ship with no SDL_Init.
# Links the real physics chain like test_power -- the engine is stack-owned,
# never created through the process global.
$(TESTDIR)/test_physics_kernel: $(TESTDIR)/obj/test_physics_kernel.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# The S4.7 step() kernel (#1685 P1 S4.7b): step(World&, const Inputs&, dt, Sink&,
# View&) runs headless with NO game.o on the link -- the TU split's proof. Adds
# the kernel TUs (world/tick/sink/clock) + the two non-Game TUs step()/world.o
# reach (guidance: the ascent law; audio: stageVehicle's crash sound). Everything
# else is already in TBASE. The linker is the oracle for anything more.
$(TESTDIR)/test_step_kernel: $(TESTDIR)/obj/test_step_kernel.o $(TESTDIR)/obj/world.o \
        $(TESTDIR)/obj/tick.o $(TESTDIR)/obj/sink.o $(TESTDIR)/obj/clock.o \
        $(TESTDIR)/obj/guidance.o $(TESTDIR)/obj/audio.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# Pure graph logic; links TCOMMON only for ~Vehicle teardown symbols.
$(TESTDIR)/test_staging: $(TESTDIR)/obj/test_staging.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

$(TESTDIR)/test_staging_dv: $(TESTDIR)/obj/test_staging_dv.o $(TESTDIR)/obj/staging.o $(TESTDIR)/obj/fuelgraph.o $(TESTDIR)/obj/shipdef.o
	$(CXX) -o $@ $^

# Headless (init() rebuilds the compound, never enterWorld).
$(TESTDIR)/test_dock: $(TESTDIR)/obj/test_dock.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# The attitude CAPABILITY model (#425 step B): attitudeAuthority() reads the hull's
# COM, so it needs the real-Bullet TUs (init() without enterWorld, as in test_dock).
$(TESTDIR)/test_authority: $(TESTDIR)/obj/test_authority.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# Real load_system on res/systems/solar_system.json: the sanctioned
# retrograde encodings (orbit via orb_incl > 90 deg, spin via axial_tilt > 90).
$(TESTDIR)/test_retrograde: $(TESTDIR)/obj/test_retrograde.o $(TESTDIR)/obj/system.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# Real load_system on res/systems/*.json: the "skybox" field (the star field
# is system data now, not a src/skybox.cpp hard-code).
$(TESTDIR)/test_skybox: $(TESTDIR)/obj/test_skybox.o $(TESTDIR)/obj/system.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# The root "belts" array: annulus data for the orbital maps (src/system.cpp).
$(TESTDIR)/test_belts: $(TESTDIR)/obj/test_belts.o $(TESTDIR)/obj/system.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# Authored orb_incl/lon_asc_node must survive the round trip through the rail
# state and the plane-angle routine (issue #171).
$(TESTDIR)/test_railangles: $(TESTDIR)/obj/test_railangles.o $(TESTDIR)/obj/system.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# The abs_r scenario beds (heli-*) must still match the rails of the system
# files their radii were read off.
$(TESTDIR)/test_scenarios: $(TESTDIR)/obj/test_scenarios.o $(TESTDIR)/obj/system.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# Building catalog + system world_buildings (src/buildings.cpp).
$(TESTDIR)/test_buildings: $(TESTDIR)/obj/test_buildings.o $(TESTDIR)/obj/system.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# A sanitized build of ONE test binary, in its own object dir. The rules above
# compile with $(TCC), which carries no CONFIG flags, so `make CONFIG=tsan
# $(TESTDIR)/test_buildings` reports "up to date" and hands back the unsanitized
# binary -- which is how #1339 came to claim a clean ThreadSanitizer run of the
# threaded survey that had never happened. Separate dir because a sanitizer .o
# and a plain .o must not share $(TESTDIR)/obj. Exit code is TSan's: 0 clean,
# 66 a race was reported (same contract as tsan-run).
#   make tsan-test                          # the survey/lattice test
#   make tsan-test TSANTEST=test_wheels     # another one
#   make tsan-test TEST_ARGS="--survey Kerbin --jobs 8"
TSANTEST ?= test_buildings
TSANOBJ  := $(TESTDIR)/tsanobj
TSFLAGS   = $(TCC) -g3 -fsanitize=thread,undefined -Wno-odr
TS_OBJS   = $(subst /obj/,/tsanobj/,$(TCOMMON_OBJS))
$(TSANOBJ)/tbase: $(TS_OBJS) $(TARCH)
	@mkdir -p $(TSANOBJ)
	$(CXX) $(TSFLAGS) -r -o $@ $(TS_OBJS) -Wl,--whole-archive $(TARCH) -Wl,--no-whole-archive
$(TSANOBJ)/%.o: src/%.cpp
	@mkdir -p $(TSANOBJ)
	$(CXX) $(TSFLAGS) -MMD -MP $(TINC) -c $< -o $@
$(TSANOBJ)/%.o: tests/%.cpp
	@mkdir -p $(TSANOBJ)
	$(CXX) $(TSFLAGS) -MMD -MP $(TINC) -c $< -o $@
$(TSANOBJ)/$(TSANTEST)_tsan: $(TSANOBJ)/$(TSANTEST).o $(TSANOBJ)/system.o $(TSANOBJ)/tbase
	$(CXX) $(TSFLAGS) -o $@ $^ $(TSYS)

.PHONY: tsan-test
TEST_ARGS ?=
tsan-test: $(TSANOBJ)/$(TSANTEST)_tsan
	@TSAN_OPTIONS="suppressions=$(CURDIR)/tsan.supp" ./$(TSANOBJ)/$(TSANTEST)_tsan $(TEST_ARGS)

# Local TestCrew : Vehicle stands in for Kerbal (eva.cpp is too heavy).
$(TESTDIR)/test_contain: $(TESTDIR)/obj/test_contain.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

$(TESTDIR)/test_inertia: $(TESTDIR)/obj/test_inertia.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

$(TESTDIR)/test_inventory: $(TESTDIR)/obj/test_inventory.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# The crew pool's suit-def gate (src/part.cpp). Needs res/ and the part mint.
$(TESTDIR)/test_suitdef: $(TESTDIR)/obj/test_suitdef.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

$(TESTDIR)/test_rotation: $(TESTDIR)/obj/test_rotation.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# THE AERO BENCH (#655): one authored hull flown over a grid of alpha / beta / Mach,
# printing AND pinning the whole-surface law's answers. Constructs Parts and calls
# btBoxShape -- the compound hull is real -- so it links the shared tier. Needs res/
# (run from the repo root) since #1107: one section pins the SHIPPED body_lift anchors
# out of res/data/parts.json rather than a copy of them.
$(TESTDIR)/test_aerosweep: $(TESTDIR)/obj/test_aerosweep.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

# Needs res/ (run from the repo root).
$(TESTDIR)/test_shipload: $(TESTDIR)/obj/test_shipload.o $(TESTDIR)/obj/shipdef.o
	$(CXX) -o $@ $^

# buildStability is shipdef.cpp's own math over a BuildShip (drag.h is headers),
# so this needs no physics link -- same rule shape as test_shipload.
$(TESTDIR)/test_stability: $(TESTDIR)/obj/test_stability.o $(TESTDIR)/obj/shipdef.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_save: $(TESTDIR)/obj/test_save.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_hooks: $(TESTDIR)/obj/test_hooks.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_crew: $(TESTDIR)/obj/test_crew.o $(TESTDIR)/obj/shipdef.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_roster: $(TESTDIR)/obj/test_roster.o $(TESTDIR)/obj/crew.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_calendar: $(TESTDIR)/obj/test_calendar.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_flightlog: $(TESTDIR)/obj/test_flightlog.o
	$(CXX) -o $@ $^

# losses.h is header-only (#675), so this test links nothing but itself.
$(TESTDIR)/test_losses: $(TESTDIR)/obj/test_losses.o
	$(CXX) -o $@ $^

# Same shape for hsi.h (#1243): the figures the HSI card draws are one frame and five
# projections, so they pin without the physics chain -- including the two needle scales,
# which live in hsi.h for exactly that reason. hsi.cpp -- the end that reads a
# StaticBuilding's pose law -- is covered by the e2e cases.
$(TESTDIR)/test_hsi: $(TESTDIR)/obj/test_hsi.o
	$(CXX) -o $@ $^

# The family table is data now: science.cpp's loader (needs res/ at run
# time -- run from the repo root).
$(TESTDIR)/test_science: $(TESTDIR)/obj/test_science.o $(TESTDIR)/obj/science.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_bodylimits: $(TESTDIR)/obj/test_bodylimits.o
	$(CXX) -o $@ $^

# #687: the star's flux (src/solar.h). Pure math again, and pinned to the fact-sheet
# rows the generators read -- so the law and the authored data cannot drift together.
$(TESTDIR)/test_solar: $(TESTDIR)/obj/test_solar.o
	$(CXX) -o $@ $^

# #724 rung C: the ground's swing (src/groundtemp.h). The end points are the knobs
# utils/ground_model.py fitted from the corpus, so this is the python-law / C++-law seam.
$(TESTDIR)/test_groundtemp: $(TESTDIR)/obj/test_groundtemp.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_fmt: $(TESTDIR)/obj/test_fmt.o
	$(CXX) -o $@ $^

# Header-only resdir overlay pins (#1542); no src objects needed.
$(TESTDIR)/test_resdir: $(TESTDIR)/obj/test_resdir.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_orbit: $(TESTDIR)/obj/test_orbit.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_orbitsample: $(TESTDIR)/obj/test_orbitsample.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_transfer: $(TESTDIR)/obj/test_transfer.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_porkchop: $(TESTDIR)/obj/test_porkchop.o
	$(CXX) -o $@ $^

# #745 adds the map-type/level table and the colour ramp to the same file: the window's two
# combos read the table, so its invariants (unique names, real levels, a CLI name per label)
# are the only thing keeping a new layer from shipping half-wired.
$(TESTDIR)/test_surfmap: $(TESTDIR)/obj/test_surfmap.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_eva: $(TESTDIR)/obj/test_eva.o
	$(CXX) -o $@ $^

# camera.o pins the LOD px measure against the real projection matrix.
$(TESTDIR)/test_terrain: $(TESTDIR)/obj/test_terrain.o $(TESTDIR)/obj/camera.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_drag: $(TESTDIR)/obj/test_drag.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_audio: $(TESTDIR)/obj/test_audio.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_jet: $(TESTDIR)/obj/test_jet.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_jobs: $(TESTDIR)/obj/test_jobs.o $(TESTDIR)/obj/job.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_orbitmap: $(TESTDIR)/obj/test_orbitmap.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_orbitcam: $(TESTDIR)/obj/test_orbitcam.o $(TESTDIR)/obj/camera.o
	$(CXX) -o $@ $^

# pick.cpp needs the full vehicle/physics chain (compound hull cast).
$(TESTDIR)/test_pick: $(TESTDIR)/obj/test_pick.o $(TESTDIR)/obj/pick.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

$(TESTDIR)/test_settings: $(TESTDIR)/obj/test_settings.o $(TESTDIR)/obj/settings.o $(TESTDIR)/obj/keys.o
	$(CXX) -o $@ $^

$(TESTDIR)/test_keys: $(TESTDIR)/obj/test_keys.o $(TESTDIR)/obj/keys.o
	$(CXX) -o $@ $^

# Both VERSION copies inside the test binary need it: tests/test_cli.cpp:40 compares
# the macro in test_cli.o against the string cli.o prints.
$(TESTDIR)/obj/cli.o $(TESTDIR)/obj/test_cli.o: src/version.h
$(TESTDIR)/test_cli: $(TESTDIR)/obj/test_cli.o $(TESTDIR)/obj/cli.o $(TESTDIR)/obj/siminput.o
	$(CXX) -o $@ $^

# The GLM <-> Bullet 3x3 orientation convention (physics.cpp setPosRot /
# GetOrient) is one transpose away from being wrong: Bullet stores matrices
# row-major, GLM column-major. This pins the quaternion round trip AND the
# physical rotation it produces, so a "cleanup" that goes back to element-wise
# conversion fails loudly. Bullet only -- no GL, no SDL.
# On the tier, like every other Bullet test (#994): it used to list $(BULLET3_OBJS)
# as a prerequisite AND take $(TLIBS), so the archives appeared twice on the link, and
# it was the one test link mixing plain objects with raw LTO archives -- which is what
# made ld print "incremental linking of LTO and non-LTO objects ... bypass whole program
# optimization", and what re-ran the LTO partition over BulletCollision on every relink,
# where -Wodr reports GIM_CONTACT's two declarations (int vs GUINT m_feature1).
$(TESTDIR)/test_orient: $(TESTDIR)/obj/test_orient.o $(TBASE)
	$(CXX) -O2 -Wl,--gc-sections -o $@ $^ $(TSYS)

TESTS = test_frames test_spawn test_attitude test_slew3d test_gimbal test_actuators test_wheels test_water test_buildingorbit test_buildingair test_angmath test_inlinevec test_rcs test_thrust test_guidance test_fuel \
        test_power test_staging test_staging_dv test_dock test_authority test_aerosweep test_contain test_inertia test_inventory \
        test_suitdef \
        test_rotation test_shipload test_stability test_save test_crew test_roster test_calendar \
        test_flightlog test_losses test_hsi test_science test_bodylimits \
        test_orbit test_orbitsample test_transfer test_porkchop test_surfmap test_eva \
        test_terrain test_drag test_solar test_groundtemp test_audio test_jet test_jobs test_orbitmap test_orbitcam \
        test_pick test_settings test_keys test_cli test_fmt test_resdir test_recorder test_retrograde test_skybox \
        test_belts test_railangles test_scenarios test_buildings test_orient test_hooks test_glslname test_lookhist test_wavesource test_skylaw test_partslaw test_worldstamp test_physics_kernel test_step_kernel test_statehash test_fleethash test_posehash test_ordershash test_stagestatehash test_spawn_bed test_scenario

# Short-name aliases: `make test_fuel` builds + runs one test (from the repo
# root -- some need res/). `make test` runs the whole set.
.PHONY: $(TESTS)
$(TESTS):
	$(MAKE) --no-print-directory $(TESTDIR)/$@
	$(TESTDIR)/$@

# Builds every test binary and runs none. `make` alone leaves them at whatever
# was last built, so the path you type next can be a binary from before the edit
# you just made -- it prints "all checks passed" and exits 0 either way. That
# read as green twice in one night, and the checks that appeared to pass had not
# compiled (#907). So: `make && make tests`, or just `make test`.
.PHONY: tests
tests: $(addprefix $(TESTDIR)/,$(TESTS))

# parts.json is STRICT while the art pin below stays advisory: unlike a mesh a painter
# touches by hand, every number in that file comes out of gen_parts.py, so a hand edit
# there has no legitimate story -- it means a generated anchor (the #635 supersonic
# anchors, #1208's broadside fix, #1203's pod allowance) was quietly overwritten and the
# flight model is the thing that ends up looking wrong.
.PHONY: test-parts
test-parts:
	@if python3 -c "import importlib.util as u; exit(1 if u.find_spec('trimesh') is None else 0)"; then \
		python3 utils/art/gen_parts.py --check --strict; \
	else \
		echo "test-parts: SKIP parts.json drift pin -- missing python module: trimesh" >&2; \
	fi

# The measurement behind the drag_*_sup anchors parts.json authors (#1099, #635, #1214):
# a Newtonian face integral over a shipped hull mesh. Manual, not in `make test` -- it
# answers an authoring question, and linking Bullet's GIMPLE archives costs a codegen
# pass (see TARCH above). Run it from the repo root:
#     make aero-faceprobe
#     build/linux-v2-znver3/tools/aero_faceprobe --part capsule_r0.5h1.5
.PHONY: aero-faceprobe
aero-faceprobe: $(ARCHDIR)/tools/aero_faceprobe
	@echo "run it from the repo root:  $(ARCHDIR)/tools/aero_faceprobe --part capsule_r0.5h1.5"
$(ARCHDIR)/tools/aero_faceprobe: utils/aero_faceprobe.cpp $(BULLET3_OBJS)
	@mkdir -p $(@D)
	$(CXX) -O2 -std=c++20 -Wall -Wextra -Wpedantic -I./src -I./middleware/bullet3/src -I./middleware/ -o $@ $< $(BULLET3_OBJS)

# The art gate (#1051, #1170): regenerate every generated mesh/texture, compare it
# byte-for-byte with what ships, then weigh the topology and uv layout a painter needs.
# Only the generators import trimesh -- the gate itself is stdlib -- so it belongs in
# `make test` (3 s) and not only in test-py, where until now nothing but a
# hand run invoked it. The half that needs no modules at all runs in CI as
# `check_mesh_pins.py --committed`.
# Advisory by default since 2026-11-25 (owner's call): asset drift prints WARN lines and the
# build stays green, because this art is edited by hand as often as it is generated -- the
# engines, adapters, nose caps and shrouds are hand-edited outright (see SHELVED in
# utils/art/check_mesh_pins.py). A self-test failure -- a rule that stopped being able to
# fail -- stays red either way. To make asset drift red again:
# `python3 utils/art/check_mesh_pins.py --strict`. parts.json is no longer in the
# advisory pile -- see test-parts above.
.PHONY: test-art
test-art:
	@if python3 -c "import importlib.util as u; exit(1 if (u.find_spec('trimesh') is None or u.find_spec('PIL') is None) else 0)"; then \
		python3 utils/art/check_mesh_pins.py; \
	else \
		echo "test-art: SKIP generated-art drift pin -- missing python module: trimesh or PIL" >&2; \
	fi

# The strict side of the same switches (utils/art/README.md, "Editing art by hand"). Red today
# by the #153 attach pile and the stamp sweep, not by art warts: check_mesh_pins prints those
# (#1191, #1173) as caveats in every mode, so a red there means a pin stopped being true
# (#1631). Run one when you want the whole pile in front of you, or before adding a generated
# asset so its drift has nowhere to hide.
.PHONY: art-strict
art-strict:
	@fails=""; for c in "utils/art/check_mesh_pins.py --strict" \
		"utils/art/gen_parts.py --check --strict" "utils/check_ship_skin.py --strict"; do \
		python3 $$c || fails="$$fails `basename $$c`"; \
	done; \
	if [ -n "$$fails" ]; then echo "art-strict: red:`echo $$fails`" >&2; exit 1; fi

# The geom-stamp half: the same fixture sweep tests/test_shipload.cpp runs as a WARN, with
# stale stamps red. A stale stamp is what makes the loader refuse a saved ship, so the fix
# is `python3 utils/art/restamp.py` and then rebuild.
.PHONY: geom-strict
geom-strict: tests
	@OSP_STRICT_GEOM=1 $(TESTDIR)/test_shipload

# Runs the whole list rather than stopping at the first red test: the old
# `$(foreach ... || exit 1; )` aborted it, so one failure near the front hid which tests
# never ran (nine silently skipped in tmp/maketest_526b.log). The summary exists because
# the per-test "N checks, M red" lines scroll away over 52 tests. No dependency on
# the game binary: no unit test spawns ./osp (they link the code they test), and e2e
# passes --game the binary it asked for.
# The commit gate's own rule, checked before the tests: a comment run over 3 lines is
# refused whether it is spelled with // or as a /* */ block whose interiors are prose
# (#1458). It asks pygments what is a comment; no pygments means a loud red, not a pass.
# The shapes test drives a real scratch repo, so it sees what hand-written diffs
# cannot: git's own rename/copy detection (#1468).
.PHONY: test-hooks
test-hooks:
	@python3 utils/git-hooks/pre-commit --self-test
	@python3 utils/git-hooks/gate_shapes.py

.PHONY: test
test: test-gen test-parts test-art test-hooks $(addprefix $(TESTDIR)/,$(TESTS))
	@fail=""; n=0; \
	for t in $(TESTS); do \
	  n=`expr $$n + 1`; \
	  $(TESTDIR)/$$t || fail="$$fail $$t"; \
	done; \
	if [ -n "$$fail" ]; then \
	  echo "make test: $$n run, FAILED:$$fail" >&2; \
	  exit 1; \
	fi

# Python data-gen self-tests: the sci_phase "mirrors system.cpp epoch state"
# invariant, the sci_dist moon-home warning, committed science-field
# invariants on every shipped system, and the skybox alignment pins against
# the COMMITTED faces (no EXRs needed) -- those pins are what catch a face set
# whose images sit under the wrong axis names, since the system JSON names a
# directory and the file names carry the face identity.
#
# Split by what they need to RUN:
# test-gen  -- pure stdlib (math/json), so it belongs inside `make test`.
#              These are the pins that catch a committed res/systems/*.json
#              drifting from its generator (#186: the ksp Kuiper radii sat
#              1.5x out for two days because nothing regenerated them).
# test-py   -- adds the pins that import third-party modules
#              (trimesh for the part meshes and for the art gate's generators,
#              numpy+PIL for the heightmap and skybox faces). parts.json is
#              the one that bites -- its generator had no row for the
#              parachute, so the next regenerate would have deleted the part
#              from the catalog. check_mesh_pins.py is #1051: the art those
#              scripts write had no drift pin at all, and four of them wrote
#              into res/ with no way to point them elsewhere. parts.json and
#              the art gate now also run inside `make test` (test-parts,
#              test-art); on a box without the modules both report themselves
#              skipped instead of quietly vanishing (#220). CI cannot run
#              either -- the lint runner installs no python modules at all --
#              so what CI runs is the gate's no-module half,
#              `check_mesh_pins.py --committed`, which weighs the shipped art
#              against TOPO without regenerating it.

# The gates that cost no compiler: hygiene, file size, JSON parseability, secret shapes,
# and a byte-compile pass over the python tooling. The Actions job runs exactly this --
# a rule that only lives in a workflow is a rule nobody can reproduce when it fails them.
# utils/ci_lint.py carries what each gate is for and, more importantly, what it skips.
.PHONY: lint
lint:
	python3 utils/ci_lint.py --self-test
	python3 utils/ci_lint.py
	python3 -m compileall -q utils e2e

.PHONY: test-gen
test-gen: lint
# A dial has to accept its own shipped default. #1589 shipped two whose -1 sentinel
# their own validator refused; this scan found three more. Static, so nothing boots.
	python3 utils/audit_cli_dials.py --check
	python3 utils/sci_phase.py
	python3 utils/sci_dist.py --self-test
	python3 utils/sci_dist.py --check res/systems/*.json
# The diff both generators' --check runs (#725). Neither generator's own --check can
# notice the shared compare going wrong -- each only weighs its own file against its
# own output -- so the helper carries its own pins.
	python3 utils/sysdiff.py
	python3 utils/gen_systems.py --check
	python3 utils/make_solar_system.py --check
# #1486: the one witness here that weighs the sky against an outside reference. Everything
# else re-derives 2*pi/(spin - orb) from the rule that authored it; this knows NOAA.
	python3 utils/sun/suncheck.py --selftest
# The order here is safe but NOT independent: gen_systems.py reads the COMMITTED
# solar_system.json (its albedos, swings, pressures and provenance strings) and re-derives the
# air-mass calibration from them (#749). If the corpus file no longer matches its generator,
# this line weighs a stale file and the next line is the one that fails -- so an out-of-date
# pair cannot slip through, but regenerating in the WRONG order (ksp first) silently bakes the
# old calibration into ksp_system.json. Regenerate solar_system first, always.
# #682's band as a refusal rather than a report. A top sets shellEdge = max(100 km,
# 1.2 top), so it moves the rot frame, the LowOrbit/HighOrbit cuts, every spawn bed and
# the atlas disk -- and drag.h bills nothing above it, so it is also where a decaying
# orbit stops feeling air. Six of fourteen air bodies sat out of band when this gate was
# written. It IMPORTS atmo_profile, the second quadrature spelling of atmo.h, so it can
# catch the law drifting and not only a mistyped authoring number; columns repeated
# across the generated system variants are weighed once.
	python3 utils/ground_model.py --self-test
	python3 utils/check_atmo_band.py --self-test
	python3 utils/check_atmo_band.py res/systems/*.json
# #153: a "surface" attach whose contact is off the parent's skin. A shorthand edge lands
# on the parent's WIDEST slice, so on a cone the part floats -- 56 shipped rows sit outside
# 2 cm today (28 contact edges over 109, 28 surface nodes over 70), 37 of them waived at the
# value each was measured when this gate was written. The gate is that a new floating mount,
# or a waived row whose gap grew past its waiver, counts: 32 do today, 13 of them grown.
# It re-spells the loader's ray rule instead of calling into it (the check_atmo_band
# / atmo_profile reasoning): a gate built on the loader's own numbers could only catch a
# bad authoring value, not the rule itself drifting.
# Advisory since 2026-11-25: that pile IS the #153 rule rather than an authoring slip, and it
# moves whenever a mesh is edited by hand, so rows print as WARN and the build stays green.
# --strict reddens them; a row the loader REFUSES (that ship does not load) stays an error.
	python3 utils/check_ship_skin.py --self-test
	python3 utils/check_ship_skin.py
# Parses EVERY case file, so a stale fixture path fails here -- on every commit
# -- instead of waiting for someone to spend an e2e run on it (#360). The index
# must match the cases anyway, so this costs one more pure-stdlib pass.
	python3 e2e/index.py --check
# The runner's own pins. No e2e case can assert about run.py itself, and the
# rule worth pinning is that a CHECK spelled `cond, "note"` parses to a tuple
# -- always true, so the assertion is dead rather than failing (#650).
	python3 e2e/run.py --self-test
# #1382: usage_record segments are not all cumulative, and the fold that assumed
# they were reported 13 edit_file calls for a session that made 103. Nothing else
# reads these logs, so a wrong fold is invisible until someone draws a conclusion
# from it -- the self-test pins the three scopes on synthetic segments. QWEN_DIR is
# forced at a path that does not exist so the gate proves it needs no real logs (CI
# has no ~/.qwen), and it must stay runnable without tabulate, which CI also lacks.
	QWEN_DIR=/nonexistent-qwen python3 utils/qwenstats --self-test
# The two commit gates (#1444): which comment run is an inline essay and which is a header,
# and when a `#` line in a message is git's template rather than text being committed. Neither
# rule was tested until one rejected three honest case headers.
	utils/git-hooks/selftest.sh

# The env `test-py`'s pins want (#1359): middleware/py_env/venv if it exists, else
# the system python3. `make` and `test-gen` never see this -- they need no modules.
PY ?= $(shell test -x middleware/py_env/venv/bin/python3 && echo middleware/py_env/venv/bin/python3 || echo python3)

# Which of the optional modules are MISSING (empty = all present). The list lives in
# requirements-art.txt rather than here, so the gate cannot drift from the manifest.
PY_MISSING = $(shell $(PY) middleware/py_env/check.py --missing art 2>/dev/null)

.PHONY: test-py
test-py: test-gen
	@# What the binary statically links, and under what licence (#1002): the record is
	@# generated from the gitlinks, bootstrap.sh's GLEW pin and the vendored headers' own
	@# version macros, so a submodule bump that forgets it goes red here rather than
	@# shipping a stale attribution in the .deb. No optional modules needed.
	python3 utils/gen_third_party.py --check
	@if [ -n "$(PY_MISSING)" ]; then \
		echo "test-py: SKIP parts/mesh/heightmap/skybox pins -- missing python module(s): $(PY_MISSING)" >&2; \
		echo "         (see middleware/py_env/requirements.txt; CI runs none of them)" >&2; \
	else \
		$(PY) utils/art/gen_parts.py --check && \
		$(MAKE) test-art && \
		$(PY) utils/heightmaps/gen_earth_hm.py --verify && \
		$(PY) utils/terrain_hypsometry.py --check && \
		$(PY) utils/skybox/make_skybox.py --verify --out res/skybox/dsm_1024_g3_ds2; \
	fi

# The python env for the tooling (#1359). A prerequisite of nothing: `make` runs no
# python, and `make test-gen` runs stdlib-only python. Build it when you want art,
# qstats tables or the report scripts; `make pydeps` says what the current env has.
.PHONY: pyenv pydeps
pyenv:
	python3 -m venv middleware/py_env/venv
	middleware/py_env/venv/bin/pip install -q -r middleware/py_env/requirements.txt
	@middleware/py_env/venv/bin/python3 middleware/py_env/check.py

pydeps:
	@$(PY) middleware/py_env/check.py

# Regenerate the third-party record (#1002) -- utils/doc/THIRD-PARTY.md and the .deb's
# licence-text install list. `make test-py` checks it; this writes it.
.PHONY: third-party
third-party:
	python3 utils/gen_third_party.py

# E2E runner (e2e/run.py). Headless via xvfb-run when no display.
# CASES names the cases. `make e2e-all` is the whole battery -- slow enough
# that it belongs to `make release`, not to a working loop.
#   make e2e CASES="save/172 vab/177"
# JOBS=N overrides parallel cases (default 2).
CASES ?=
JOBS ?=
E2E_JOBS = $(if $(JOBS),--jobs $(JOBS),)
# The index must match the cases before the runner starts; after editing a
# case, `make e2e-index` (or python3 e2e/index.py) refreshes it.
.PHONY: e2e e2e-all e2e-index
e2e: all
	@test -n "$(CASES)" || { \
		echo 'Name cases: make e2e CASES="save/172 vab/177", or make e2e-all.'; \
		exit 1; }
	python3 e2e/index.py --check
	python3 e2e/run.py $(CASES) $(E2E_JOBS) --game $(BINDIR)/$(TARGET)

# Every case in e2e/cases/: no selectors means the whole battery. CASES is
# rejected rather than ignored, so `make e2e-all CASES=...` cannot quietly run
# everything when one case was wanted.
# The battery runs wide because its cost is each case's scripted wall-clock
# timeline, not CPU: a native case is a quarter of a core on the EGL path, and
# 286 cases at --jobs 6 took 498 s against 2960 s of summed case time. Wine
# stays serialized inside run.py regardless of this. JOBS=N still overrides.
E2E_ALL_JOBS ?= 6
e2e-all: all
	@test -z "$(CASES)" || { \
		echo 'e2e-all runs every case; name cases with make e2e CASES="...".'; \
		exit 1; }
	python3 e2e/index.py --check
	@# The sun tie (#1486): the shipped binary's own [solar] elevation against this
	@# repo's model of the same system JSON and the NOAA reference, at instants derived
	@# from the site's clock. Four boots, ~15 s, and it fails before the battery.
	python3 utils/sun/suncheck.py --against-game $(BINDIR)/$(TARGET)
	python3 e2e/run.py --jobs $(if $(JOBS),$(JOBS),$(E2E_ALL_JOBS)) --game $(BINDIR)/$(TARGET)

# The atlas-dossier slice (#838): every case that asks for --atlas-dump reads the same
# atlasDossier() rows, so inserting, renaming or re-padding one Science-tab row can break
# all of them at once -- that is exactly how two went red unseen behind #793 and #830.
# The pattern is anchored to an ARGS line: several cases discuss --atlas-dump in their
# commentary without passing it, and a prose match would run a case that proves nothing.
# CI cannot boot the game (lint.yml compiles NOTHING), so this is the local version of
# that gate: named, cheap (~2 min), and nothing to remember after a UI-row change.
E2E_DOSSIER = $(shell grep -rl '^ARGS.*--atlas-dump' e2e/cases | sed -e 's#^e2e/cases/##' -e 's#\.txt$$##')
.PHONY: e2e-dossier
e2e-dossier: all
	@test -n "$(E2E_DOSSIER)" || { echo 'e2e-dossier: no case asks for --atlas-dump.'; exit 1; }
	python3 e2e/index.py --check
	python3 e2e/run.py $(E2E_DOSSIER) $(E2E_JOBS) --game $(BINDIR)/$(TARGET)

e2e-index:
	python3 e2e/index.py

# Regenerate the windows .ico from the master PNG (needs ImageMagick; IM6
# users: MAGICK=convert). Sizes cover Explorer/taskbar up to 500% DPI;
# committed so the cross build needs no image tooling.
MAGICK ?= magick
.PHONY: icon
icon:
	$(MAGICK) release/openspaceprogram.png -define icon:auto-resize=16,24,32,48,64,128,256 release/openspaceprogram.ico

# Advisory: the .ico is a hand-regenerated artifact, so it can silently
# predate the PNG it was baked from. Warn before packaging.
.PHONY: icon-check
icon-check:
	@if [ release/openspaceprogram.png -nt release/openspaceprogram.ico ]; then \
		echo "warning: release/openspaceprogram.png is newer than the .ico -- run make icon" >&2; \
	fi

# Release artifacts in dist/ (gitignored). Per-OS trees use the same
# <os>-<march>-<mtune> ARCHDIR tokens.
DISTDIR=dist
LINUX_BIN=$(BUILDROOT)/linux-$(MARCH_TOK)-$(MTUNE_TOK)/release/osp
WINDOWS_BIN=$(BUILDROOT)/windows-$(MARCH_TOK)-$(MTUNE_TOK)/release/osp.exe
# Cached under tmp/. APPIMAGE_EXTRACT_AND_RUN so it works without FUSE.
APPIMAGETOOL=tmp/appimagetool-x86_64.AppImage
# Wine parity smoke (not the full matrix): the four cases that boot the game
# and fly a ship, native selectors spelled out so they cannot over-match.
# run.py auto-serializes .exe games.
WINE_CASES ?= harness/01-smoke vab/52-vab-launch vab/57-vab-launch-orbit vab/58-vab-launch-body

# Package only (no test/e2e gates). Version from `version` target; dirty
# trees keep -dirty in the name. Each archive carries LICENSE.md and, under doc/,
# THIRD-PARTY.md with the per-library notice texts in doc/third-party/: these tarballs link
# the same static libraries as the .deb, so the same texts have to travel (#1002).
.PHONY: artifacts
artifacts: icon-check
	@$(MAKE) --no-print-directory version
	@python3 utils/gen_third_party.py --check
	@$(MAKE) --no-print-directory all
	@$(MAKE) --no-print-directory OS=windows all
	@x86_64-w64-mingw32-objdump -h "$(WINDOWS_BIN)" | grep -q '\.rsrc' || \
		{ echo "error: $(WINDOWS_BIN) has no .rsrc -- release/osp.rc did not get linked" >&2; exit 1; }
	@LC_ALL=C x86_64-w64-mingw32-objdump -p "$(WINDOWS_BIN)" \
		| grep -qE '^Subsystem[[:space:]]+00000002' || \
		{ echo "error: $(WINDOWS_BIN) is a console-subsystem exe -- -mwindows is missing from the link, so players get a console window" >&2; exit 1; }
	@VER=$$(sed -n 's/^#define VERSION "\(.*\)"/\1/p' src/version.h); \
	if [ -z "$$VER" ]; then \
		echo "error: no version string (src/version.h missing?)" >&2; exit 1; \
	fi; \
	case "$$VER" in *-dirty*) \
		echo "warning: version '$$VER' marks a dirty tree (tag it for a clean name)";; \
	esac; \
	STAGE=tmp/release; \
	rm -rf "$$STAGE"; \
	for layout in osp-$$VER-linux osp-$$VER-windows osp-$$VER-linux+windows; do \
		mkdir -p "$$STAGE/$$layout"; \
		cp -r res "$$STAGE/$$layout/"; \
		cp LICENSE.md release/README.md "$$STAGE/$$layout/"; \
		mkdir -p "$$STAGE/$$layout/doc/third-party"; \
		cp utils/doc/THIRD-PARTY.md "$$STAGE/$$layout/doc/"; \
		cp utils/doc/third-party/* "$$STAGE/$$layout/doc/third-party/"; \
	done; \
	cp "$(LINUX_BIN)"   "$$STAGE/osp-$$VER-linux/"; \
	cp "$(WINDOWS_BIN)" "$$STAGE/osp-$$VER-windows/"; \
	cp "$(LINUX_BIN)"   "$$STAGE/osp-$$VER-linux+windows/"; \
	cp "$(WINDOWS_BIN)" "$$STAGE/osp-$$VER-linux+windows/"; \
	mkdir -p $(DISTDIR); \
	(cd "$$STAGE" && tar -cJf ../../$(DISTDIR)/osp-$$VER-linux.tar.xz osp-$$VER-linux) && \
	(cd "$$STAGE" && tar -cJf ../../$(DISTDIR)/osp-$$VER-linux+windows.tar.xz osp-$$VER-linux+windows) && \
	(cd "$$STAGE" && zip -r -q ../../$(DISTDIR)/osp-$$VER-windows.zip osp-$$VER-windows) && \
	rm -rf "$$STAGE"
	@$(MAKE) --no-print-directory appimage
	@$(MAKE) --no-print-directory deb
	@# Braces required below: "$$DEBVER_" reads as the variable DEBVER_, which
	@# silently dropped the .deb from SHA256SUMS. && so a miss fails the target.
	@VER=$$(sed -n 's/^#define VERSION "\(.*\)"/\1/p' src/version.h); \
	DEBVER=$$(printf '%s' "$$VER" | sed -e 's/^v//' -e 's/-/~/g')-1; \
	ARCH=$$(dpkg --print-architecture); \
	(cd $(DISTDIR) && sha256sum osp-$$VER-linux.tar.xz osp-$$VER-windows.zip osp-$$VER-linux+windows.tar.xz osp-$$VER-x86_64.AppImage openspaceprogram_$${DEBVER}_$${ARCH}.deb > SHA256SUMS) && \
	ls -lh $(DISTDIR)

# AppImage via utils/make_appimage.sh. FHS AppDir so resdir::root() finds
# assets. Host-only libs (libGL, X11, Pulse, libstdc++) -- bundling libGL
# is how AppImages get black windows.
.PHONY: appimage
appimage:
	@$(MAKE) --no-print-directory version
	@$(MAKE) --no-print-directory all
	@VER=$$(sed -n 's/^#define VERSION "\(.*\)"/\1/p' src/version.h); \
	if [ -z "$$VER" ]; then \
		echo "error: no version string (src/version.h missing?)" >&2; exit 1; \
	fi; \
	bash utils/make_appimage.sh "$(LINUX_BIN)" "$$VER" $(DISTDIR) $(APPIMAGETOOL)

# Debian package via utils/make_deb.sh (also a fast path, no gates).
.PHONY: deb
deb:
	@$(MAKE) --no-print-directory version
	@$(MAKE) --no-print-directory all
	@# The package carries THIRD-PARTY.md and the licence texts of everything statically
	@# linked, so the record has to match the tree it was built from (#1002).
	@python3 utils/gen_third_party.py --check
	bash utils/make_deb.sh $(DISTDIR) "$(LINUX_BIN)"

# Gates first (unit + the whole e2e battery + wine parity smoke), then package.
# The battery is slow -- that is the price of coverage -- so it runs here and
# nowhere in a working loop. e2e-all widens it to E2E_ALL_JOBS cases at once.
.PHONY: release
release: icon-check
	@$(MAKE) --no-print-directory test
	@$(MAKE) --no-print-directory e2e-all
	@$(MAKE) --no-print-directory OS=windows all
	@python3 e2e/run.py --game $(WINDOWS_BIN) $(WINE_CASES)
	@$(MAKE) --no-print-directory artifacts

# GL probe: Mesa 26 rejects draws in default VAO 0 -- need a real
# glGenVertexArrays VAO. Needs a display: `DISPLAY=:99 make test-gl`.
.PHONY: test-gl
test-gl:
	@mkdir -p $(TESTDIR)
	$(CXX) -O2 -std=c++20 -DGLEW_STATIC -I./middleware/sdl3/include -I./middleware/glew/include $(LTO) tests/test_vertexless.c $(GL_LIBS) -o $(TESTDIR)/test_gl_vao
	$(TESTDIR)/test_gl_vao

# Config variants (separate recursive makes, no clean between): make / debug /
# asan / tsan. imgui/implot follow OBJDIR (TSan needs them instrumented).
# Middleware is shared/uninstrumented. ASan: detect_leaks=0 hides registry
# leaks. TSan: use `make tsan-run` (needs ./tsan.supp).
.PHONY: debug
debug:
	@$(MAKE) --no-print-directory CONFIG=debug all

# windows asan: this mingw ships no ASan runtime -- probe first (the real
# attempt dies at link after a full compile).
.PHONY: asan
asan:
ifeq ($(OS),windows)
	@printf 'int main() { return 0; }\n' > tmp/asan_probe.cpp && \
	  x86_64-w64-mingw32-g++ -static -fsanitize=address tmp/asan_probe.cpp -o tmp/asan_probe.exe 2>tmp/asan_probe.err \
	  && { rm -f tmp/asan_probe.cpp tmp/asan_probe.exe tmp/asan_probe.err; } \
	  || { echo "error: windows asan unavailable here: this mingw toolchain has no ASan runtime for x86_64-w64-mingw32 (probe: $$(head -1 tmp/asan_probe.err 2>/dev/null))" >&2; \
	       echo "       use the linux asan config, or a toolchain that ships a mingw ASan runtime (full asan validation was deferred to a real Windows box anyway -- phase 1, Risks)" >&2; \
	       rm -f tmp/asan_probe.cpp tmp/asan_probe.err tmp/asan_probe.exe; exit 1; }
	@rm -f tmp/asan_probe.exe
	@$(MAKE) --no-print-directory CONFIG=asan all
else
	@$(MAKE) --no-print-directory CONFIG=asan all
endif

# Heap/CPU profiling build: real -O2, full DWARF, no LTO. Separate tree, and
# the binary is named osp_prof so ./osp never points at an instrumented build.
.PHONY: prof
prof:
	@$(MAKE) --no-print-directory CONFIG=prof all

# Run the profiling build under heaptrack; the trace lands in tmp/heaptrack/.
# GAME_ARGS passes game args (run from the repo root -- the game needs res/)
# and MUST carry --timeout: the offscreen window can't be closed, so without it
# the trace runs until you Ctrl-C.
# SDL_VIDEODRIVER=offscreen, not xvfb-run: an Xvfb swap blocks on vsync, so a
# 10 s trace only captures ~70 frames. Offscreen paces at ~60 fps, i.e. ~8x the
# frames -- and per-frame allocation counts are exactly what we are looking for.
# %p in the output name (heaptrack expands it to the pid) so a new run never
# eats the last trace.
# Analyze with: heaptrack_print -f tmp/heaptrack/heap-<pid>.zst -T 1
# For steady-state work, run twice with different --timeout and diff them:
#   heaptrack_print -f a.zst -d b.zst
# That cancels every startup/asset-loading allocation, which otherwise dwarfs
# the per-frame signal.
.PHONY: heap-run
heap-run: prof
ifeq ($(OS),windows)
	@echo "error: heap-run is linux-only (heaptrack has no mingw runtime)" >&2; exit 1
else
	@mkdir -p tmp/heaptrack
	SDL_VIDEODRIVER=offscreen heaptrack -o tmp/heaptrack/heap-%p $(ARCHDIR)/prof/osp_prof $(GAME_ARGS)
endif

# tsan is linux-only (mingw has no ThreadSanitizer runtime).
.PHONY: tsan
tsan:
ifeq ($(OS),windows)
	@echo "error: tsan is linux-only (mingw has no ThreadSanitizer runtime)" >&2; exit 1
else
	@$(MAKE) --no-print-directory CONFIG=tsan all
endif

# Run the TSan variant with tsan.supp. GAME_ARGS passes game args.
# Exit code is TSan's: 0 = clean, 66 = race reported.
GAME_ARGS ?=
.PHONY: tsan-run
tsan-run: tsan
	@XVFB=""; if [ -z "$$DISPLAY" ]; then XVFB="xvfb-run -a"; fi; \
	 TSAN_OPTIONS="suppressions=$(CURDIR)/tsan.supp" $$XVFB $(ARCHDIR)/tsan/osp_tsan $(GAME_ARGS)

.PHONY: san-clean
san-clean:
	rm -rf $(ARCHDIR)/asan $(ARCHDIR)/tsan $(ARCHDIR)/prof

.PHONY: clean
# Also drops imgui/implot/test objects -- stale ones silently survive an
# ISA/LTO/PGO change otherwise. Rebuild cost is seconds.
clean:
	$(rm) $(OBJECTS) $(OBJECTS:.o=.d)
	rm -rf $(OBJDIR) $(TESTDIR)

.PHONY: remove
remove: clean
	$(rm) $(BINDIR)/$(TARGET)
	rm -rf $(TESTDIR)
ifeq ($(OS),windows)
	# windows remove leaves the linux ./osp symlink alone
	@echo "note: left the linux ./osp symlink alone"
else
	$(rm) osp
endif

# Pull in generated header deps (-MMD above). Silent when absent.
-include $(DEPS)
-include $(wildcard $(TESTDIR)/obj/*.d)
