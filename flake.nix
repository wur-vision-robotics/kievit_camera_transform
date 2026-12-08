{
  description = "Kievit nest pixels to camera/machine coordinates over ZeroMQ";

  # Same cache and pinned inputs as termworks/pixy.
  nixConfig = {
    extra-substituters = [ "https://cache.bresilla.com/bresilla" ];
    extra-trusted-public-keys = [ "bresilla:zsecaZYIrjCJQS4AuGPmEVU5PRkiMmB/Mds3KaCzTvE=" ];
  };
  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs?rev=4c1018dae018162ec878d42fec712642d214fdfa";
    flake-utils.url = "github:numtide/flake-utils";
  };
  outputs = { self, nixpkgs, flake-utils, ... }:
    flake-utils.lib.eachSystem [ "x86_64-linux" "aarch64-linux" ] (system:
      let
        pkgs = import nixpkgs { inherit system; };
        libraries = with pkgs; [ opencv4 zeromq cppzmq nlohmann_json ];
        # Export attributes, not shellHook-only values: Oslo's nix_develop()
        # imports print-dev-env values without running shellHook by default.
        toolchain = {
          CC = "${pkgs.stdenv.cc}/bin/cc";
          CXX = "${pkgs.stdenv.cc}/bin/c++";
          AR = "${pkgs.stdenv.cc.bintools.bintools}/bin/ar";
          NEST_NIX_ENV = "1";
        };
      in {
        devShells.default = pkgs.mkShell (toolchain // {
          packages = with pkgs; [ xmake pkg-config gdb ];
          buildInputs = libraries;
        });
        packages.nest_to_camera = self.packages.${system}.default;
        apps.default = {
          type = "app";
          program = "${self.packages.${system}.default}/bin/nest_to_camera";
          meta.description = "Subscribe to Kievit detections and convert nest coordinates";
        };
        apps.nest_to_camera = self.apps.${system}.default;
        checks.nest_to_camera = self.packages.${system}.default;

        packages.default = pkgs.stdenv.mkDerivation {
          pname = "nest-to-camera";
          version = builtins.head (builtins.match
            ".*local PROJECT_VERSION = \"([0-9.]+)\".*" (builtins.readFile ./xmake.lua));
          src = pkgs.lib.cleanSourceWith {
            src = ./.;
            filter = path: type:
              pkgs.lib.cleanSourceFilter path type &&
              !(builtins.elem (baseNameOf path)
                [ "build" ".xmake" ".direnv" "result" "calibration.json" ]);
          };
          nativeBuildInputs = with pkgs; [ xmake pkg-config ];
          buildInputs = libraries;
          env = toolchain;
          dontConfigure = true;
          buildPhase = ''
            runHook preBuild
            export XDG_CACHE_HOME="$TMPDIR/xmake-cache"
            export XMAKE_ROOT=y
            xmake release-build
            runHook postBuild
          '';
          doCheck = true;
          checkPhase = ''
            runHook preCheck
            xmake build test_geometry
            ./build/test_geometry
            runHook postCheck
          '';
          installPhase = ''
            runHook preInstall
            install -Dm755 build/nest_to_camera "$out/bin/nest_to_camera"
            install -Dm644 calibration.example.json "$out/share/nest_to_camera/calibration.example.json"
            install -Dm644 README.md "$out/share/doc/nest_to_camera/README.md"
            runHook postInstall
          '';
          doInstallCheck = true;
          installCheckPhase = ''
            runHook preInstallCheck
            "$out/bin/nest_to_camera" --help >/dev/null
            runHook postInstallCheck
          '';
          meta = {
            description = "Convert Kievit bounding boxes to metric camera and machine coordinates";
            mainProgram = "nest_to_camera";
            platforms = [ "x86_64-linux" "aarch64-linux" ];
          };
        };
      });
}
