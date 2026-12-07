{
  description = "mesh-sampling: a tool and library to convert meshes to pointclouds / convex files";

  inputs = {
    mc-rtc-nix.url = "github:mc-rtc/nixpkgs";
    flake-parts.follows = "mc-rtc-nix/flake-parts";
    systems.follows = "mc-rtc-nix/systems";
  };

  outputs =
    inputs:
    inputs.mc-rtc-nix.lib.mkFlakoboros inputs (
      { lib, ... }:
      let
        cppStandards = [
          "17"
          "20"
        ];
        mkCppOverlay = std: _final: prev: {
          mesh-sampling = prev.mesh-sampling.overrideAttrs {
            cmakeFlags = prev.mesh-sampling.cmakeFlags ++ [ "-DCMAKE_CXX_STANDARD=${std}" ];
          };
        };
      in
      {
        extraPackages = [ "ninja" ];
        extends = lib.foldl' (acc: std: acc // { "cpp${std}" = mkCppOverlay std; }) { } cppStandards;
        overrideAttrs.mesh-sampling =
          { drv-prev, pkgs-final, ... }:
          {
            src = lib.cleanSource ./.;
            buildInputs = [
              pkgs-final.cli11
              pkgs-final.jrl-cmakemodules
            ];
            nativeBuildInputs = drv-prev.nativeBuildInputs ++ [
              pkgs-final.gtest
              pkgs-final.ninja
            ];
            cmakeFlags = (drv-prev.cmakeFlags or [ ]) ++ [
              "-GNinja"
              (lib.cmakeBool "BUILD_TESTING" true)
            ];
            doCheck = true;
            meta.mainProgram = "mesh_sampling";
          };
      }
    );
}
