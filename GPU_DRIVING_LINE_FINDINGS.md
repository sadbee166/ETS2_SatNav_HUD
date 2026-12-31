# GPU driving-line world-pass integration

## Capture evidence

RenderDoc 1.47 replay of `F:/workspace_git/ETS2_DLSS/captures/renderdoc/taa_diagnosis`.
All three gameplay captures render the main view at 2560 × 1440. The world pass uses
four G-buffer targets, three RGBA16F and one RGBA16_UINT, and D32S8 depth.

| Capture | Main G-buffer draws | Main depth preparation | HDR composition | First supported world forward draw | Native TAA | Post-processing |
|---|---:|---:|---:|---:|---:|---:|
| `taa_always_sharp.rdc` | 8707–12093 | 12121 | 12448 | 12517 | 13539 | 13569 |
| `taa_always_soft.rdc` | 7707–10936 | 10964 | 11221 | 11290 | 12240 | 12270 |
| `taa_disabled.rdc` | 9573–12846 | 12874 | 13165 | 13234 | — | 14156 |

The composition shader (`47b05e6cc78dda15c83bea7004311d89`, DXBC checksum)
writes linear HDR RGBA16F. The preceding R16_FLOAT main-depth preparation
shader (`28be226d4bb5113ade2228b06924c3e8`) distinguishes the main view from
its earlier mirror passes. The same underlying depth texture is bound for
both operations. For example, in the sharp capture both use resource 7397,
but depth preparation uses DSV 786728 and composition uses DSV 786738.
The forward draw uses the latter DSV and the composition RTV 786737.

The first forward draws are cab emissive geometry (depth viewport 0.9–1.0).
The first supported world-forward material uses the same RGBA16F color and
D32S8 depth, with reversed-Z `GREATER_EQUAL` and viewport 0.01–0.9.
The line is injected immediately before this world draw. Subsequent native
forward material draws and temporal/post-processing passes operate on the
same composited scene. The signature set also recognizes two other captured
forward materials with the same VS b0 layout. No injection occurs without a
matching main-depth/composition/forward sequence.

At event 12517 in the sharp capture the live VS b0 has model-to-view in
float4 rows 0–3 and model-to-clip in rows 4–7. The recovered projection has
P00 ≈ 0.6293248, P11 ≈ 1.1187994, P02 ≈ −0.0000457286, P12 ≈ 0.000224884,
P22 ≈ 0.000124991, P23 ≈ 0.200024991 and P32 = −1. Native depth is finite-far
reversed Z, including the native temporal jitter. Since these matrices
include a model transform, the renderer cancels that transform in its vertex
shader and combines the native projection with the current SDK camera pose
and sector. The world model origin is not available in this constant block.

## Runtime architecture

- `Dx11CabCapture` recognizes known pixel shader checksums at creation and
  tracks a single successful injection per frame on the immediate context.
- `WindscreenHud` publishes a shared immutable driving-line frame. The callback
  obtains the current camera pose and renders using the existing attachments.
- `Dx11DrivingLineRenderer` binds its own shaders and b1, uses native VS b0
  directly, and leaves the output-merger render targets and viewport bound.
  It uses premultiplied linear RGB and preserves scene alpha, with depth writes
  disabled. It restores the pipeline states and constant ranges it modifies.
- The driving line uses one instanced draw and two dynamic uploads. The former
  scene and overlay depth snapshots, texture copies, depth SRVs, and swapchain
  line draws are removed. The windscreen HUD retains its cab/TAA capture and
  Present/DLSS rendering.

The road offset remains 0.120 m. `world_luminance = 0.010` is an initial
linear-scene brightness scale based on the native forward emissive convention.
Both values are adjustable in `[driving_line]` with bilingual comments.

## Verification

Release build with MSVC/Ninja completed. All six CTest suites passed. The
DX11 WARP fixture renders a single marker using captured native VS constants,
checks the projected center follows the native matrix, checks vehicle and cab
occlusion, verifies RGB contribution, preserves scene alpha, leaves depth
unchanged and restores the relevant pipeline bindings. It also renders the
full arrow/thread/glow frame. The optional `hud_dx11_tests --world-fixture`
mode consumes `main_depth.cso`, `composition.cso` and `forward.cso` exported
from the sharp capture at events 12121, 12448 and 12517. It passed using
actual captured shader bytecode and distinct views of a shared depth texture.
Captured shader binaries are kept outside source control.

Live gameplay visual and frame-time comparisons are pending. In particular,
verify external camera, scenes with no recognized forward material, effects
settings that alter depth preparation, DLSS scaling/jitter, rain, night
exposure, camera movement and road elevation. The captures demonstrate this
sequence in their specific settings and do not establish coverage of every
ETS2 render configuration or that the SDK camera pose exactly matches the
render-thread camera. FPS and temporal stability must be measured in game.
