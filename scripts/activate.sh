export ISAACSIM_PATH="${ISAACSIM_PATH:-$HOME/isaacsim}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_zenoh_cpp}"
if [[ "$RMW_IMPLEMENTATION" == "rmw_zenoh_cpp" && -f "$CONDA_PREFIX/lib/librmw_zenoh_cpp.so" ]]; then
    export LD_PRELOAD="$CONDA_PREFIX/lib/librmw_zenoh_cpp.so${LD_PRELOAD:+:$LD_PRELOAD}"
fi
export RUST_LOG="${RUST_LOG:-zenoh=warn,zenoh_config=error}"
export BIO_DEMO_ROOT="$PIXI_PROJECT_ROOT"
if [[ -f "$PIXI_PROJECT_ROOT/install/setup.bash" ]]; then
    source "$PIXI_PROJECT_ROOT/install/setup.bash"
fi
