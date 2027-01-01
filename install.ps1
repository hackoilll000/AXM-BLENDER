# AXM-BLENDER v10.0.0 Portable Installer (Windows PowerShell)
param(
    [string]$InstallDir = "$env:LOCALAPPDATA\axm-blender\bin"
)

$ErrorActionPreference = "Stop"
New-Item -ItemType Directory -Force -Path $InstallDir | Out-Null

$Src = "build\axm-blender.exe"
if (-not (Test-Path $Src)) {
    if (Get-Command gcc -ErrorAction SilentlyContinue) {
        New-Item -ItemType Directory -Force -Path "build" | Out-Null
        $Files = @(
            "ffi/axm_pool.c","ffi/axm_simd.c","ffi/wgpu_backend.c","ffi/axm_png.c",
            "ffi/axm_mesh.c","ffi/axm_bvh.c","ffi/sph_simd.c","ffi/physics_c11.c",
            "ffi/gltf_loader.c","ffi/axm_renderer.c","ffi/axm_qa.c","ffi/axm_mcp.c",
            "ffi/axm_preview.c","ffi/axm_main.c"
        )
        & gcc -std=c11 -O3 -Wall -Wextra -Werror -DNDEBUG @Files -lm -lpthread -lws2_32 -o $Src
    } else {
        throw "No prebuilt $Src and gcc not found in PATH."
    }
}

Copy-Item -Force $Src (Join-Path $InstallDir "axm-blender.exe")
Write-Host "[AXM-BLENDER v10.0.0] Installed to $InstallDir\axm-blender.exe"
