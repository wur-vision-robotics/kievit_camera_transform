-- One version for Xmake, Oslo's version recipe and the Nix package.
local PROJECT_VERSION = "0.1.0"

set_project("nest_to_camera")
set_version(PROJECT_VERSION)
set_xmakever("2.8.5")
set_languages("cxx17")
set_warnings("all", "extra", "pedantic")
set_config("builddir", "build/xmake")
add_rules("mode.debug", "mode.release")

-- Dependencies from Xrepo; a matching system package is used when present.
add_requires("opencv", "zeromq", "cppzmq", "nlohmann_json")

for _, entry in ipairs({
    {name = "nest_to_camera", source = "src/nest_to_camera.cpp", default = true},
    {name = "test_geometry", source = "tests/test_geometry.cpp", default = false},
    {name = "zmq_check", source = "tools/zmq_check.cpp", default = false},
    {name = "zmq_watch", source = "tools/zmq_watch.cpp", default = false},
}) do
    target(entry.name)
        set_kind("binary")
        set_default(entry.default)
        set_targetdir("build")
        add_files(entry.source)
        add_packages("opencv", "zeromq", "cppzmq", "nlohmann_json")
    target_end()
end

-- The same task -> configure -> build pattern used by termworks/pixy.
-- `os` at file-load time is a smaller sandbox: use the task's process API.
do
    local process
    local fail
    local root = path.absolute(os.scriptdir())
    local function run(arguments)
        process.execv(process.programfile(), arguments, {curdir = root})
    end
    local function configure(mode)
        local arguments = {"f", "-c", "-y", "-m", mode}
        -- Respect Nix's wrapped toolchain, including the C++ driver for linking.
        for flag, variable in pairs({cc = "CC", cxx = "CXX", ld = "CXX", sh = "CXX", ar = "AR"}) do
            local tool = process.getenv(variable)
            if tool and tool ~= "" then table.insert(arguments, "--" .. flag .. "=" .. tool) end
        end
        run(arguments)
        -- Both modes use stable output names; force a relink when switching.
        process.tryrm(path.join(root, "build", "nest_to_camera"))
        process.tryrm(path.join(root, "build", "test_geometry"))
    end
    local function register(name, description, action)
        task(name)
            set_category("nest")
            set_menu({usage = "xmake " .. name, description = description, options = {}})
            on_run(function()
                process = os
                fail = raise
                action()
            end)
        task_end()
    end
    register("nest-build", "Build the debug subscriber", function()
        configure("debug")
        run({"build", "nest_to_camera"})
    end)
    register("release-build", "Build the optimized subscriber", function()
        configure("release")
        run({"build", "nest_to_camera"})
    end)
    register("nest-test", "Build and run the geometry/protocol tests", function()
        configure("release")
        run({"build", "nest_to_camera"})
        run({"build", "test_geometry"})
        process.execv(path.join(root, "build", "test_geometry"), {}, {curdir = root})
    end)
    register("package-check", "Check runnable output and required project files", function()
        for _, name in ipairs({"build/nest_to_camera", "calibration.example.json", "README.md",
                                "xmake.lua", ".make.lua", ".env.lua", "flake.nix", "flake.lock"}) do
            if not os.isfile(path.join(root, name)) then fail("Missing package input: " .. name) end
        end
        process.execv(path.join(root, "build", "nest_to_camera"), {"--help"}, {curdir = root})
    end)
    register("clean-all", "Remove build output and Xmake configuration", function()
        process.tryrm(path.join(root, "build"))
        process.tryrm(path.join(root, ".xmake"))
    end)
end
