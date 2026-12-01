# A081 and VR700 optical mesh evaluation

Use the integrated native source with the A081 driver, Vulkan and BUILD_TESTING enabled. Set NATIVE_SOURCE to that checkout, NATIVE_BUILD to its configured host build directory, and OPTICS_OUT to a disk-backed result directory. The image readback uses the selected host Vulkan ICD and requires the Khronos validation layer. The Python analyses require NumPy.

```sh
cmake --build "$NATIVE_BUILD" --target a081-optics-samples a081-optics-readback
mkdir -p "$OPTICS_OUT/shaders"
for shader in distortion.comp mesh.vert mesh.frag
do
    glslangValidator -V "-I$NATIVE_SOURCE/src/xrt/compositor/shaders" \
        "$NATIVE_SOURCE/src/xrt/compositor/shaders/$shader" \
        -o "$OPTICS_OUT/shaders/$shader.spv" || exit 1
done
for model in a081 vr700
do
    python3 "$NATIVE_SOURCE/tests/a081_optics_accuracy.py" \
        --samples "$NATIVE_BUILD/tests/a081-optics-samples" \
        --out "$OPTICS_OUT/samples" --model "$model" --edge-cells 160 --cells 192 304 || exit 1
done
python3 "$NATIVE_SOURCE/tests/a081_optics_readback.py" \
    --program "$NATIVE_BUILD/tests/a081-optics-readback" \
    --shaders "$OPTICS_OUT/shaders" --samples "$OPTICS_OUT/samples" --out "$OPTICS_OUT/readback"
```

The reference calls the model's production polynomial at the centre of every 1920 by 1832 physical pixel in each eye after applying the panel rotation. The compute reference uses the production LUT dimension and linear interpolation between knots. Graphics uses the driver-emitted float positions and RGB texture coordinates, 32-bit strip indices and per-eye index offsets. The mesh interpolation uses the actual strip diagonal and barycentric weights, including around the edge-dense knots.

The static accuracy budget used for this experiment is a maximum Euclidean displacement of 0.5 source pixels across the entire panel in every colour channel. It includes UVs whose filter footprint lies outside the source. The reports also include the visible-region maximum, RMS error, counts of changing black classifications, and the maximum change in the linear filter weight at the black border. They report the measured Steam benchmark source sizes (1552 by 1628 on VR700 and 1532 by 1604 on MIX), the 1832 by 1920 upright panel source, and 2564 by 2688 oversampling. P99 uses the 99th percentile of all source-pixel distances within each eye and colour channel.

The GPU run feeds the same model's mesh, index buffer and LUT into the production mesh vertex/fragment and distortion compute SPIR-V. It captures both eyes at full physical resolution with identical start/end poses and with a controlled two-degree yaw change during scanout. A spatially varying RGB image exposes changes between the two interpolation methods. Adjacent solid red and blue eyes in a shared atlas expose cross-eye sampling at the filter boundary. The RGBA8 output and per-run Vulkan validation messages are retained with hashes. This is an offscreen geometric and sampling test. Display scanout and wearer acceptance require the headset.
