-- Pure device/control tests: no rbfx SDK, Rust or real assets needed.
target("drive-input-test")
    set_kind("binary")
    set_default(false)
    add_files(path.join(os.projectdir(), "tests/drive_input_test.cpp"))
    add_includedirs(path.join(os.projectdir(), "app"))
    if is_plat("windows") then
        add_cxxflags("/UNDEBUG")
    else
        add_cxxflags("-UNDEBUG")
    end
    set_targetdir(path.join(os.projectdir(), "build/bin"))

-- Native C++ consumer verifies the shared library ABI across the language boundary.
target("bridge-smoke")
    set_kind("binary")
    set_default(true)
    add_files(path.join(os.projectdir(), "tests/bridge_smoke.cpp"))
    add_includedirs(path.join(os.projectdir(), "include"))
    add_deps("rd3-bridge")
    add_linkdirs(path.join(os.projectdir(), "target/release"))
    add_links("rd3_bridge")
    add_rpathdirs(path.join(os.projectdir(), "target/release"))
    set_targetdir(path.join(os.projectdir(), "build/bin"))
