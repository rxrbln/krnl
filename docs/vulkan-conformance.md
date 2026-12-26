# Vulkan conformance

State of libvk against the Khronos conformance suite (VK-GL-CTS 1.4.7.2, list `vk-default`, about 1.69 million cases).
The suite runs on the development host with libvk and the software pipe; it has not run on krnl or a GPU yet.

## Sample of 2026-12-17

Every 20th case, 103643 in total:

| Result | Cases |
|---|---|
| Pass | 9958 |
| Not supported | 93513 |
| Fail | 169 |
| Crash | 3 |

libvk is a Vulkan 1.0 driver, so cases of later versions and of extensions it lacks count as not supported.

## Open

- **Blits** (`api.copy_and_blit`, 158 cases): `vkCmdBlitImage` from compressed formats is refused by gpu-srv, although
  Vulkan requires them as a source. Also suspected from reading the code: conversions between integer formats and
  mirrored slices. A draw that samples the source would cover them. Linear filtering between the slices of 3D images
  (kPipeBlitRegion with a second source slice) is done by the software blit only; hardware drivers take the nearer
  slice.
- **Logic operations** (`pipeline.*.logic_op_na_formats`, 4): the software pipe ignores them for sRGB and float
  targets and keeps blending off since 2026-12-24; not rerun yet.
- **Device creation** (`api.object_management`, 6): `VK_ERROR_EXTENSION_NOT_PRESENT`, the extension is not identified.
- **Occlusion queries** (`query_pool.occlusion_query.get_reset_results*`, 3): a segmentation fault, probably the missing
  `vkResetQueryPool` of Vulkan 1.2.
- **Vulkan 1.1:** multiview, maintenance 1 to 3, descriptor update templates, YCbCr conversion and others.
- **On krnl:** the C++ runtime and the unfinished port of the suite are on the branches `cxx-port` (krnl) and
  `cxx-runtime` (ports).
