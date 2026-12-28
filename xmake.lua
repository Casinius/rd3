set_project("rd3-rbfx", "0.1.0")
set_version("0.1.0")
set_languages("cxx17")
set_policy("build.warning", true)
set_policy("build.fence", true)
add_rules("mode.debug", "mode.release")
set_defaultmode("release")

-- Xmake is the project entry point. rbfx itself remains on upstream CMake.
local root = os.projectdir()
local rbfx_dir = path.join(root, "third_party/rbfx")
local rbfx_build = path.join(root, "build/rbfx")
local manifest = path.join(root, "Cargo.toml")
includes("build-support/smoke.lua")

local function add_phony(name, action)
    target(name)
        set_kind("phony")
        set_default(false)
        set_group("migration")
        on_buildcmd(function (_, batchcmds)
            action(batchcmds)
            batchcmds:show_progress(100, "${color.build.target}completed %s", name)
        end)
end

local function cargo(batchcmds, args)
    local argv = {args[1], "--manifest-path", manifest, "-j", "2"}
    for i = 2, #args do table.insert(argv, args[i]) end
    batchcmds:vrunv("cargo", argv, {curdir = root})
end

add_phony("rd3-native-test", function (batchcmds)
    batchcmds:mkdir(path.join(root, "build/tmp"))
    for _, config in ipairs({"Debug", "Release"}) do
        local native_build = path.join(root, "build/native-" .. config:lower())
        batchcmds:mkdir(native_build)
        batchcmds:vrunv("cmake", {
            "-S", path.join(root, "cpp"), "-B", native_build,
            "-G", "Unix Makefiles", "-DCMAKE_BUILD_TYPE=" .. config,
            "-DBUILD_TESTING=ON",
        }, {curdir = root})
        batchcmds:vrunv("cmake", {"--build", native_build, "--parallel", "2"},
            {curdir = root, envs = {TMPDIR = path.join(root, "build/tmp")}})
        batchcmds:vrunv("ctest", {"--test-dir", native_build, "--output-on-failure"}, {curdir = root})
    end
end)

add_phony("rd3-core-test", function (batchcmds)
    cargo(batchcmds, {"test", "-p", "rd3-core"})
end)

add_phony("rd3-sim-test", function (batchcmds)
    cargo(batchcmds, {"test", "-p", "rd3-sim"})
end)

add_phony("rd3-vehicle-data-test", function (batchcmds)
    cargo(batchcmds, {"test", "-p", "rd3-vehicle-data"})
end)

add_phony("rd3-race-shim-test", function (batchcmds)
    cargo(batchcmds, {"test", "-p", "rd3-race-shim"})
end)

add_phony("rd3-ffi-test", function (batchcmds)
    cargo(batchcmds, {"test", "-p", "rd3-bridge"})
end)

add_phony("rd3-bridge", function (batchcmds)
    cargo(batchcmds, {"build", "--release", "-p", "rd3-bridge"})
end)

add_phony("rd3-ffi-parity", function (batchcmds)
    cargo(batchcmds, {"test", "-p", "rd3-bridge", "ffi_matches_direct_core", "--", "--ignored"})
end)

add_phony("rbfx-configure", function (batchcmds)
    batchcmds:mkdir(rbfx_build)
    batchcmds:vrunv("cmake", {
        "-S", rbfx_dir, "-B", rbfx_build,
        "-G", "Unix Makefiles",
        "-DCMAKE_BUILD_TYPE=RelWithDebInfo",
        "-DCMAKE_INSTALL_PREFIX=" .. path.join(rbfx_build, "install"),
        "-DBUILD_SHARED_LIBS=ON",
        "-DURHO3D_ENABLE_ALL=ON",
        "-DURHO3D_PROFILING=OFF",
        "-DURHO3D_TOOLS=ON",
        "-DURHO3D_PLAYER=OFF",
        "-DURHO3D_EDITOR=OFF",
        "-DURHO3D_SAMPLES=OFF",
        "-DURHO3D_TESTING=OFF",
        "-DURHO3D_PCH=ON",
        "-DURHO3D_PACKAGING=OFF",
        "-DURHO3D_EXTRAS=OFF",
    }, {curdir = root})
end)

add_phony("rbfx-build", function (batchcmds)
    batchcmds:mkdir(path.join(root, "build/tmp"))
    batchcmds:vrunv("cmake", {"--build", rbfx_build, "--parallel", "2"},
        {curdir = root, envs = {TMPDIR = path.join(root, "build/tmp")}})
end)

add_phony("rbfx-app-configure", function (batchcmds)
    batchcmds:mkdir(path.join(root, "build/app"))
    batchcmds:vrunv("cmake", {
        "-S", path.join(root, "app"), "-B", path.join(root, "build/app"),
        "-G", "Unix Makefiles",
        "-DCMAKE_BUILD_TYPE=RelWithDebInfo",
        "-DBUILD_SHARED_LIBS=ON",
        "-DRBFX_SDK_DIR=" .. path.join(rbfx_build, "install"),
        "-DUrho3D_DIR=" .. path.join(rbfx_build, "install/share/Urho3D/CMake"),
    }, {curdir = root})
end)

add_phony("rbfx-app", function (batchcmds)
    cargo(batchcmds, {"build", "--release", "-p", "rd3-bridge"})
    batchcmds:mkdir(path.join(root, "build/tmp"))
    batchcmds:vrunv("cmake", {
        "--build", path.join(root, "build/app"), "--parallel", "2",
    }, {curdir = root, envs = {TMPDIR = path.join(root, "build/tmp")}})
end)

add_phony("rbfx-install", function (batchcmds)
    batchcmds:vrunv("cmake", {"--install", rbfx_build, "--config", "RelWithDebInfo"}, {curdir = root})
end)
