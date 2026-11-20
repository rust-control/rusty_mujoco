# Development Rules

## Setup

Please introduce Nix and  then`nix develop` would be enough for most development.

(This is recommended because Nix-workflow can cover both Nix users and non-Nix users while other ways can't cover Nix users.)

## How to Follow Upstream's Releases

0. <git> Create & switch to a new branch.

1. <nix> Search https://github.com/NixOS/nixpkgs/commits/master/pkgs/by-name/mu/mujoco commit history and find specific commit that bumps `pkgs.mujoco` to the version to update. (e.g. MuJoCo 3.11.0 is bumped by [`cc551d3bc5defdc1419e169016899bb50db52905`](https://github.com/NixOS/nixpkgs/commit/cc551d3bc5defdc1419e169016899bb50db52905)). Then update this repo's `flake.nix` to pin the new version of `nixpkgs-pin-mujoco-...`. e.g.:

    ```nix
    # Before (3.10.0)
    nixpkgs-pin-mujoco-3_10_0.url = "github:nixos/nixpkgs/775bdd0467f3de2fb5017830d00fa1f573b2ecda";

    # After (3.11.0)
    nixpkgs-pin-mujoco-3_11_0.url = "github:nixos/nixpkgs/cc551d3bc5defdc1419e169016899bb50db52905";

    # (with renaming all `nixpkgs-pin-mujoco-3_10_0` to `nixpkgs-pin-mujoco-3_11_0`)
    ```

2. <nix> Run `nix develop`.

3. <rust> Bump the crate version in `Cargo.toml`. Versioning rule: basically sync with upstream version, and add patch suffix for binding-specific updates.

4. <rust> Run `cargo run -p rusty_mujoco_bindgen` at repository top. Basically this should complete a version-up. If this omit errors, submit an GitHub Issue. (and then coding agents should stop working and report it to people)
