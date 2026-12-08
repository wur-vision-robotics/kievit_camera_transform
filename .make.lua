local make = oslo.make
local NAME = "nest_to_camera"
local BIN = "build/" .. NAME
local VERSION = assert(oslo.fs.read("xmake.lua"):match('local PROJECT_VERSION = "([%d%.]+)"'))
local HAVE_NIX = oslo.run{"sh", "-c", "command -v nix", capture = true}.ok

local function xmake(...)
    -- Do not choose an unrelated host Xmake just because it is on PATH.
    -- NEST_NIX_ENV is exported by the flake, including through Oslo direnv.
    if os.getenv("NEST_NIX_ENV") == "1" then return sh.xmake(...) end
    if HAVE_NIX then return sh.nix("develop", "--command", "xmake", ...) end
    error("Nix is required: install Nix, then run oslo make build or nix develop")
end
local function report()
    local stat = oslo.fs.stat(BIN)
    if stat then print(('%s %s: %d bytes'):format(NAME, VERSION, stat.size)) end
end

make.recipe({name = "version", desc = "print the project version", run = function()
    print(('%s v%s'):format(NAME, VERSION))
end})
make.recipe({name = "build", desc = "build the debug subscriber with Nix dependencies", run = function()
    xmake("nest-build")
    report()
end})
make.alias("b", "build")
make.recipe({name = "release-build", desc = "build the optimized subscriber", run = function()
    xmake("release-build")
    report()
end})
make.recipe({name = "test", desc = "run geometry, protocol and ZeroMQ tests", run = function()
    xmake("nest-test")
end})
make.alias("t", "test")
make.recipe({name = "clean", desc = "remove build output", run = function()
    xmake("clean-all")
end})
make.recipe({name = "compile", desc = "clean and build", deps = {"clean", "build"}})
make.alias("c", "compile")
make.recipe({name = "package-check", desc = "check the executable and package inputs", run = function()
    xmake("package-check")
end})
make.recipe({name = "verify", desc = "build, test and check package inputs", deps = {"test", "package-check"}})
make.alias("v", "verify")

make.recipe({
    name = "run", desc = "build and subscribe to the detector", deps = {"build"},
    params = {
        {"--calibration", desc = "calibration JSON", default = "calibration.json"},
        {"--endpoint", desc = "ZeroMQ endpoint", default = "ipc:///tmp/kievit/detections.ipc"},
        {"--anchor", desc = "center or bottom-center", default = "center"},
        {"--max-age-s", desc = "maximum capture age in seconds", default = "1.0"},
    },
    run = function(args)
        xmake("run", NAME, "--calibration", args.calibration, "--endpoint", args.endpoint,
              "--anchor", args.anchor, "--max-age-s", tostring(args.max_age_s))
    end,
})
make.alias("r", "run")
make.recipe({
    name = "calibration", desc = "create a calibration template without overwriting existing calibration",
    deps = {"build"},
    params = {{"--path", desc = "output JSON", default = "calibration.json"}},
    run = function(args) xmake("run", NAME, "--write-template", args.path) end,
})
make.recipe({name = "nix-build", desc = "build the Nix package", run = function()
    sh.nix("build", ".#nest_to_camera", "-L")
end})
make.recipe({name = "nix-check", desc = "check the flake and package tests", run = function()
    sh.nix("flake", "check", "-L")
end})
make.recipe({name = "install", desc = "install the Nix package in your profile", run = function()
    sh.nix("profile", "install", ".#nest_to_camera")
end})
