{
  description = "Tang Primer 25K SPI Flash Emulator";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
    rust-overlay = {
      url = "github:oxalica/rust-overlay";
      inputs.nixpkgs.follows = "nixpkgs";
    };
    yosys-src = {
      url = "git+https://github.com/ArthurHeymans/yosys?ref=norbert-experimental&submodules=1";
      flake = false;
    };
    apicula-src = {
      url = "github:ArthurHeymans/apicula/norbert-experimental";
      flake = false;
    };
    siloom-src = {
      url = "github:ArthurHeymans/siloom";
      flake = false;
    };
  };

  outputs =
    {
      self,
      nixpkgs,
      flake-utils,
      rust-overlay,
      yosys-src,
      apicula-src,
      siloom-src,
    }:
    flake-utils.lib.eachSystem [ "x86_64-linux" ] (
      system:
      let
        pkgs = import nixpkgs {
          inherit system;
          overlays = [ (import rust-overlay) ];
          config.allowUnfree = true;
        };

        rustToolchain = pkgs.rust-bin.stable.latest.default.override {
          extensions = [
            "rust-src"
            "rust-analyzer"
            "rustfmt"
            "clippy"
          ];
          targets = [ "wasm32-unknown-unknown" ];
        };

        rustPlatform = pkgs.makeRustPlatform {
          cargo = rustToolchain;
          rustc = rustToolchain;
        };

        siloom = rustPlatform.buildRustPackage {
          pname = "siloom";
          version = "0.1.0";
          src = siloom-src;
          cargoLock.lockFile = "${siloom-src}/Cargo.lock";
          cargoBuildFlags = [
            "-p"
            "siloom-cli"
          ];
          doCheck = false;
        };

        experimentalApicula = pkgs.python3Packages.apycula.overrideAttrs (_: {
          version = "0.33+norbert";
          src = apicula-src;
          SETUPTOOLS_SCM_PRETEND_VERSION = "0.33+norbert";
        });
        experimentalYosys = pkgs.yosys.overrideAttrs (old: {
          version = "0.69+norbert";
          src = yosys-src;
          cmakeFlags = old.cmakeFlags ++ [
            "-DYOSYS_CHECKOUT_INFO=${yosys-src.rev}"
            "-DYOSYS_WITHOUT_SLANG=ON"
          ];
          doCheck = false;
        });
        # Keep the CLI exactly in sync with the wasm-bindgen crate in
        # tool/Cargo.lock. Mismatched versions cannot process its Wasm output.
        wasmBindgenCli = pkgs.runCommand "wasm-bindgen-cli-0.2.127" { } ''
          mkdir -p $out/bin
          install -m755 ${
            pkgs.fetchzip {
              url = "https://github.com/wasm-bindgen/wasm-bindgen/releases/download/0.2.127/wasm-bindgen-0.2.127-x86_64-unknown-linux-musl.tar.gz";
              hash = "sha256-X6rT4cwbJaCX/oyWX8NDN4u6uUS/Io5axRy8nvUQi7I=";
            }
          }/{wasm-bindgen,wasm-bindgen-test-runner,wasm2es6js} $out/bin/
        '';

        # Gowin EDA, Education edition. cdn.gowinsemi.com.cn no longer has it.
        gowinSrc = pkgs.stdenv.mkDerivation {
          name = "gowin-eda-edu-src";
          src = pkgs.fetchurl {
            url = "https://eda.gowinsemi.cn/Gowin_V1.9.11.03_Education_Linux.tar.gz";
            hash = "sha256-b9OS90c7JNhHtvjr3HoYXFkYJro12NDlF5YQMNRG+fc=";
          };
          sourceRoot = ".";
          installPhase = ''
            mkdir -p $out
            cp -r * $out/
            rm -f $out/IDE/lib/libfreetype.so* || true
          '';
        };

        gowinFhs = pkgs.buildFHSEnv {
          name = "gowin-fhs";
          targetPkgs =
            pkgs: with pkgs; [
              stdenv.cc.cc.lib
              libx11
              libxext
              libxrender
              libxtst
              libxi
              libxrandr
              libxcomposite
              libxcursor
              libxdamage
              libxfixes
              libxscrnsaver
              libxcb
              libxcb-util
              libxcb-image
              libxcb-keysyms
              libxcb-render-util
              libxcb-wm
              libGL
              libGLU
              libdrm
              mesa
              fontconfig
              freetype
              libpng12
              glib
              zlib
              dbus
              expat
              libuuid
              systemd
              alsa-lib
              libpulseaudio
              nss
              nspr
              krb5
              cups
              wayland
              libxkbcommon
              qt5.qtbase
              qt5.qtmultimedia
              qt5.qtserialport
              qt5.qtwayland
              gst_all_1.gstreamer
              gst_all_1.gst-plugins-base
              bash
              coreutils
            ];
          runScript = "bash";
        };

        # Run a Gowin tool from a writable copy of the IDE.
        gowinTool =
          name: environment:
          pkgs.writeShellScriptBin name ''
            set -e
            WORKSPACE_DIR="$HOME/.local/share/gowin-eda-edu"

            if [ ! -d "$WORKSPACE_DIR/IDE" ]; then
              echo "First run: Setting up Gowin IDE workspace..."
              mkdir -p "$WORKSPACE_DIR"
              cp -r ${gowinSrc}/* "$WORKSPACE_DIR/"
              chmod -R u+w "$WORKSPACE_DIR"
              echo "Setup complete!"
            fi

            unset QT_QPA_PLATFORMTHEME QT_STYLE_OVERRIDE
            ${environment}

            exec ${gowinFhs}/bin/gowin-fhs -c \
              'cd "$0" && LD_LIBRARY_PATH="$1/lib" exec "$1/bin/${name}" "''${@:2}"' \
              "$PWD" "$WORKSPACE_DIR/IDE" "$@"
          '';
        # Without a display: GOWIN's PnR tool uses Qt OpenGL widgets, which fail
        # with "Could not initialize GLX" if a DISPLAY is set without a working
        # GLX implementation (e.g. over Xvfb without Mesa swrast).
        gwSh = gowinTool "gw_sh" ''
          unset DISPLAY
          export QT_QPA_PLATFORM=offscreen
        '';
        gwIde = gowinTool "gw_ide" ''
          export QT_QPA_PLATFORM=xcb QT_XCB_GL_INTEGRATION=none
        '';
        developmentInputs = with pkgs; [
          experimentalYosys
          experimentalApicula
          siloom
          iverilog
          llvm # llvm-objcopy for the firmware
          openfpgaloader
          verilator
          gtkwave
          gnumake
          libftdi1
          rustToolchain
          trunk
          wasmBindgenCli
          pkg-config
          udev
          # make test-soc-net
          curl
          dnsmasq
          dosfstools
          iproute2
          iputils
          mtools
          util-linux
          websocat
        ];
      in
      {
        packages = {
          yosys = experimentalYosys;
          apicula = experimentalApicula;
          inherit siloom;
        };

        checks.oss-toolchain =
          pkgs.runCommand "norbert-oss-toolchain-tests"
            {
              nativeBuildInputs = [
                experimentalYosys
                (pkgs.python3.withPackages (_: [ experimentalApicula ]))
                pkgs.iverilog
              ];
            }
            ''
              python3 -m unittest discover -s ${apicula-src}/tests
              for script in opt/memory_map_const_wr opt/opt_dff_shared_mux \
                            techmap/tribuf_nested techmap/tribuf_pad_read \
                            verilog/dynamic_range_lhs_stride arch/gowin/buffers; do
                yosys -Q -q -s ${yosys-src}/tests/$script.ys
              done
              mkdir -p tests/arch/gowin techlibs/gowin
              cp ${yosys-src}/tests/arch/gowin/* tests/arch/gowin/
              cp ${yosys-src}/techlibs/gowin/cells_sim.v techlibs/gowin/
              chmod -R u+w tests techlibs
              cd tests/arch/gowin
              export YOSYS=yosys
              bash bidir.sh
              bash bram.sh
              touch $out
            '';

        devShells.oss = pkgs.mkShell {
          buildInputs = developmentInputs;
        };

        # RTL proofs don't need the board mapping forks or vendor tools.
        devShells.formal = pkgs.mkShellNoCC {
          packages = with pkgs; [ gnumake sby z3 ];
        };

        devShells.default = pkgs.mkShell {
          buildInputs = [
            gwSh
            gwIde
          ]
          ++ developmentInputs;

          shellHook = ''
            echo "Tang Primer 25K SPI Flash Emulator Development Environment"
            echo ""
            echo "Available tools:"
            echo "  gw_sh            - Gowin CLI synthesis (Education Edition)"
            echo "  gw_ide           - Gowin IDE GUI"
            echo "  yosys            - Verilog linting and gate-level tests"
            echo "  siloom, gowin_pack - Open-source synthesis, place and route"
            echo "  openFPGALoader   - FPGA programming"
            echo "  verilator        - Verilog simulation"
            echo "  gtkwave          - Waveform viewer"
            echo "  ftdi_eeprom      - FT2232H EEPROM programmer"
            echo "  cargo            - Rust build tool (including wasm32 target support)"
            echo "  wasm-bindgen      - Generate browser bindings for the Web UI"
            echo "  trunk             - Build and serve the Web UI"
            echo ""
            echo "Build commands:"
            echo "  make build       - Synthesize with gw_sh (CLI)"
            echo "  make build-oss   - Experimental open-source build"
            echo "  make prog        - Program FPGA (volatile)"
            echo "  make flash       - Program to flash (persistent)"
            echo "  make lint        - Lint with yosys"
            echo "  make tool        - Build spi-flash-tool"
            echo "  make webui-serve - Build and serve the browser UI"
            echo ""
          '';
        };
      }
    );
}
