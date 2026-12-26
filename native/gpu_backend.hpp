#ifndef AXM_GPU_BACKEND_HPP
#define AXM_GPU_BACKEND_HPP

#include <string>
#include <vector>
#include <cstdint>
#include <cstring>
#include <dlfcn.h>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace axm {

enum class ComputeBackendType {
    CpuOpenMPSimd,
    VulkanCompute
};

struct ComputeDeviceInfo {
    ComputeBackendType type = ComputeBackendType::CpuOpenMPSimd;
    std::string backend_name = "CPU-OpenMP-SIMD";
    std::string device_name = "Host Multi-Core CPU";
    int threads = 1;
    bool vulkan_driver_loaded = false;
    bool gpu_available = false;
};

namespace gpu_detail {

// Minimal standard C Vulkan ABI types for zero-header dynamic probe (no <vulkan/vulkan.h> required)
using VkResult = int32_t;
using VkInstance = void*;
using VkPhysicalDevice = void*;

struct VkApplicationInfo {
    int32_t sType;
    const void* pNext;
    const char* pApplicationName;
    uint32_t applicationVersion;
    const char* pEngineName;
    uint32_t engineVersion;
    uint32_t apiVersion;
};

struct VkInstanceCreateInfo {
    int32_t sType;
    const void* pNext;
    uint32_t flags;
    const VkApplicationInfo* pApplicationInfo;
    uint32_t enabledLayerCount;
    const char* const* ppEnabledLayerNames;
    uint32_t enabledExtensionCount;
    const char* const* ppEnabledExtensionNames;
};

struct VkPhysicalDeviceProperties {
    uint32_t apiVersion;
    uint32_t driverVersion;
    uint32_t vendorID;
    uint32_t deviceID;
    uint32_t deviceType;
    char deviceName[256];
    uint8_t pipelineCacheUUID[16];
    uint8_t limits_and_sparse[560];
};

using PFN_vkCreateInstance = VkResult (*)(const VkInstanceCreateInfo*, const void*, VkInstance*);
using PFN_vkDestroyInstance = void (*)(VkInstance, const void*);
using PFN_vkEnumeratePhysicalDevices = VkResult (*)(VkInstance, uint32_t*, VkPhysicalDevice*);
using PFN_vkGetPhysicalDeviceProperties = void (*)(VkPhysicalDevice, VkPhysicalDeviceProperties*);

} // namespace gpu_detail

class ComputeBackend {
public:
    ComputeDeviceInfo info;

    ComputeBackend() { detect(); }

    void detect() {
        info = ComputeDeviceInfo{};
        #ifdef _OPENMP
        info.threads = omp_get_max_threads();
        #endif
        info.backend_name = "CPU-OpenMP-SIMD";
        info.device_name = "OpenMP Parallel SIMD (" + std::to_string(info.threads) + " threads)";

        // Runtime Vulkan ICD probe via dlopen (zero crash on headless CPU containers)
        void* lib = dlopen("libvulkan.so.1", RTLD_LAZY | RTLD_LOCAL);
        if (!lib) lib = dlopen("libvulkan.so", RTLD_LAZY | RTLD_LOCAL);
        if (!lib) return;

        auto p_create = reinterpret_cast<gpu_detail::PFN_vkCreateInstance>(dlsym(lib, "vkCreateInstance"));
        auto p_destroy = reinterpret_cast<gpu_detail::PFN_vkDestroyInstance>(dlsym(lib, "vkDestroyInstance"));
        auto p_enum = reinterpret_cast<gpu_detail::PFN_vkEnumeratePhysicalDevices>(dlsym(lib, "vkEnumeratePhysicalDevices"));
        auto p_props = reinterpret_cast<gpu_detail::PFN_vkGetPhysicalDeviceProperties>(dlsym(lib, "vkGetPhysicalDeviceProperties"));

        if (p_create && p_destroy && p_enum && p_props) {
            info.vulkan_driver_loaded = true;
            gpu_detail::VkApplicationInfo app{};
            app.sType = 0; // VK_STRUCTURE_TYPE_APPLICATION_INFO
            app.pApplicationName = "AXM-BLENDER";
            app.applicationVersion = 6;
            app.pEngineName = "AXM_HYPER";
            app.engineVersion = 6;
            app.apiVersion = (1u << 22) | (2u << 12);

            gpu_detail::VkInstanceCreateInfo ci{};
            ci.sType = 1; // VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO
            ci.pApplicationInfo = &app;

            gpu_detail::VkInstance inst = nullptr;
            if (p_create(&ci, nullptr, &inst) == 0 && inst) {
                uint32_t dev_count = 0;
                if (p_enum(inst, &dev_count, nullptr) == 0 && dev_count > 0) {
                    std::vector<gpu_detail::VkPhysicalDevice> devs(dev_count);
                    if (p_enum(inst, &dev_count, devs.data()) == 0 && !devs.empty()) {
                        gpu_detail::VkPhysicalDeviceProperties props{};
                        std::memset(&props, 0, sizeof(props));
                        p_props(devs[0], &props);
                        if (props.deviceName[0] != '\0') {
                            info.gpu_available = true;
                            info.type = ComputeBackendType::VulkanCompute;
                            info.backend_name = "VulkanCompute+CPUHybrid";
                            info.device_name = std::string(props.deviceName);
                        }
                    }
                }
                p_destroy(inst, nullptr);
            }
        }
        dlclose(lib);
    }

    // Parallel tiled dispatch helper used by Rasterizer, Hybrid BVH, and 2x Upscaler
    template <typename TileFn>
    static void dispatch_2d_tiles(int width, int height, int tile_size, TileFn&& fn) {
        int tx_count = (width + tile_size - 1) / tile_size;
        int ty_count = (height + tile_size - 1) / tile_size;
        int total_tiles = tx_count * ty_count;
        #pragma omp parallel for schedule(dynamic, 1)
        for (int tid = 0; tid < total_tiles; ++tid) {
            int tx = tid % tx_count;
            int ty = tid / tx_count;
            int x0 = tx * tile_size;
            int y0 = ty * tile_size;
            int x1 = (x0 + tile_size < width) ? (x0 + tile_size) : width;
            int y1 = (y0 + tile_size < height) ? (y0 + tile_size) : height;
            fn(x0, y0, x1, y1);
        }
    }
};

} // namespace axm

#endif
