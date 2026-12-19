// ALVR-style Vulkan Implicit Capture Layer for SteamVR Linux (`libpico_vulkan_layer.so`)
//
// Activates ONLY inside SteamVR's `vrcompositor` process (zero overhead for all other apps).
// Intercepts `vkCreateSwapchainKHR`, `vkGetDeviceQueue`, and `vkQueuePresentKHR`, properly
// chains present wait semaphores, copies each presented 4-BPP stereo side-by-side frame via
// `vkCmdCopyImageToBuffer` into a host-visible staging buffer, and publishes it into the
// lock-free mmap seqlock buffer at:
//   $HOME/.local/share/pico-connect-linux/vr-frames.shm

#include <vulkan/vulkan.h>
#include <vulkan/vk_layer.h>

#ifndef VK_LAYER_EXPORT
#define VK_LAYER_EXPORT __attribute__((visibility("default")))
#endif

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <mutex>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <unordered_map>
#include <vector>

namespace {

constexpr uint32_t kShmMagic = 0x50564B46u; // "PVKF"
constexpr size_t kShmHeaderSize = 128;
constexpr size_t kShmSlotCapacity = 256u * 1024u * 1024u;
constexpr size_t kShmTotalSize = kShmHeaderSize + kShmSlotCapacity;

struct ShmFrameHeader {
    uint32_t magic;
    uint32_t version;
    std::atomic<uint64_t> seq;
    uint32_t width;
    uint32_t height;
    uint32_t stride;
    uint32_t format; // 1 = RGBA8, 2 = BGRA8
    int64_t timestamp_ns;
    uint8_t reserved[88];
};

static_assert(sizeof(ShmFrameHeader) == kShmHeaderSize, "ShmFrameHeader must be 128 bytes");

bool IsVrCompositorProcess() {
    if (std::getenv("PICO_CONNECT_VK_CAPTURE")) return true;
    FILE* f = std::fopen("/proc/self/comm", "r");
    if (!f) return false;
    char buf[64]{};
    if (std::fgets(buf, sizeof(buf), f)) {
        std::fclose(f);
        return std::strncmp(buf, "vrcompositor", 12) == 0;
    }
    std::fclose(f);
    return false;
}

bool IsSupported4BppFormat(VkFormat fmt) {
    switch (fmt) {
        case VK_FORMAT_R8G8B8A8_UNORM:
        case VK_FORMAT_R8G8B8A8_SRGB:
        case VK_FORMAT_B8G8R8A8_UNORM:
        case VK_FORMAT_B8G8R8A8_SRGB:
        case VK_FORMAT_A8B8G8R8_UNORM_PACK32:
        case VK_FORMAT_A8B8G8R8_SRGB_PACK32:
            return true;
        default:
            return false;
    }
}

int64_t NowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::steady_clock::now().time_since_epoch())
        .count();
}

struct InstanceData {
    VkInstance instance;
    PFN_vkGetInstanceProcAddr get_instance_proc_addr;
    PFN_vkDestroyInstance destroy_instance;
    PFN_vkGetPhysicalDeviceMemoryProperties get_phys_mem_props;
};

struct SwapchainState {
    std::mutex mu;
    uint32_t width = 0;
    uint32_t height = 0;
    VkFormat format = VK_FORMAT_UNDEFINED;
    std::vector<VkImage> images;
    VkBuffer staging_buf = VK_NULL_HANDLE;
    VkDeviceMemory staging_mem = VK_NULL_HANDLE;
    void* staging_mapped = nullptr;
    size_t staging_size = 0;
    VkCommandPool cmd_pool = VK_NULL_HANDLE;
    VkCommandBuffer cmd_buf = VK_NULL_HANDLE;
    uint32_t cmd_pool_family = UINT32_MAX;
    VkFence fence = VK_NULL_HANDLE;
    bool fence_in_flight = false;
    std::vector<VkSemaphore> copy_done_sems;
};

struct DeviceData {
    VkDevice device;
    VkPhysicalDevice phys_device;
    InstanceData* inst;
    uint32_t default_queue_family = 0;
    PFN_vkGetDeviceProcAddr get_device_proc_addr;
    PFN_vkDestroyDevice destroy_device;
    PFN_vkDeviceWaitIdle device_wait_idle;
    PFN_vkGetDeviceQueue get_device_queue;
    PFN_vkGetDeviceQueue2 get_device_queue2;
    PFN_vkCreateSwapchainKHR create_swapchain;
    PFN_vkDestroySwapchainKHR destroy_swapchain;
    PFN_vkGetSwapchainImagesKHR get_swapchain_images;
    PFN_vkQueuePresentKHR queue_present;
    PFN_vkCreateBuffer create_buffer;
    PFN_vkDestroyBuffer destroy_buffer;
    PFN_vkGetBufferMemoryRequirements get_buffer_mem_req;
    PFN_vkAllocateMemory alloc_mem;
    PFN_vkFreeMemory free_mem;
    PFN_vkBindBufferMemory bind_buffer_mem;
    PFN_vkMapMemory map_mem;
    PFN_vkUnmapMemory unmap_mem;
    PFN_vkCreateCommandPool create_cmd_pool;
    PFN_vkDestroyCommandPool destroy_cmd_pool;
    PFN_vkAllocateCommandBuffers alloc_cmd_bufs;
    PFN_vkResetCommandBuffer reset_cmd_buf;
    PFN_vkBeginCommandBuffer begin_cmd_buf;
    PFN_vkEndCommandBuffer end_cmd_buf;
    PFN_vkCmdPipelineBarrier cmd_barrier;
    PFN_vkCmdCopyImageToBuffer cmd_copy_img_to_buf;
    PFN_vkQueueSubmit queue_submit;
    PFN_vkCreateFence create_fence;
    PFN_vkDestroyFence destroy_fence;
    PFN_vkWaitForFences wait_fences;
    PFN_vkResetFences reset_fences;
    PFN_vkCreateSemaphore create_semaphore;
    PFN_vkDestroySemaphore destroy_semaphore;
    std::unordered_map<VkQueue, uint32_t> queue_families;
    std::unordered_map<VkSwapchainKHR, std::shared_ptr<SwapchainState>> swapchains;
};

std::mutex g_mu;
std::mutex g_shm_mu;
std::unordered_map<void*, InstanceData*> g_instances;
std::unordered_map<void*, DeviceData*> g_devices;
uint8_t* g_shm_ptr = nullptr;

inline void* DispatchKey(void* obj) { return *reinterpret_cast<void**>(obj); }

uint8_t* EnsureShm() {
    std::lock_guard<std::mutex> lk(g_shm_mu);
    if (g_shm_ptr) return g_shm_ptr;
    const char* home = std::getenv("HOME");
    if (!home) home = "/tmp";
    std::string dir = std::string(home) + "/.local/share/pico-connect-linux";
    ::mkdir((std::string(home) + "/.local").c_str(), 0755);
    ::mkdir((std::string(home) + "/.local/share").c_str(), 0755);
    ::mkdir(dir.c_str(), 0755);
    std::string path = dir + "/vr-frames.shm";
    int fd = ::open(path.c_str(), O_RDWR | O_CREAT, 0666);
    if (fd < 0) return nullptr;
    if (::ftruncate(fd, static_cast<off_t>(kShmTotalSize)) != 0) {
        ::close(fd);
        return nullptr;
    }
    void* p = ::mmap(nullptr, kShmTotalSize, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (p == MAP_FAILED) return nullptr;
    auto* hdr = reinterpret_cast<ShmFrameHeader*>(p);
    hdr->magic = kShmMagic;
    hdr->version = 1;
    g_shm_ptr = reinterpret_cast<uint8_t*>(p);
    return g_shm_ptr;
}

uint32_t FindHostVisibleMemType(DeviceData* dd, uint32_t type_bits) {
    VkPhysicalDeviceMemoryProperties props{};
    dd->inst->get_phys_mem_props(dd->phys_device, &props);
    VkMemoryPropertyFlags want = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    for (uint32_t i = 0; i < props.memoryTypeCount; ++i) {
        if ((type_bits & (1u << i)) && (props.memoryTypes[i].propertyFlags & want) == want) {
            return i;
        }
    }
    return UINT32_MAX;
}

bool EnsureCmdPoolForFamily(DeviceData* dd, SwapchainState& st, uint32_t qf) {
    if (st.cmd_pool != VK_NULL_HANDLE && st.cmd_buf != VK_NULL_HANDLE && st.cmd_pool_family == qf) {
        return true;
    }
    if (st.fence_in_flight && st.fence) {
        dd->wait_fences(dd->device, 1, &st.fence, VK_TRUE, UINT64_MAX);
        st.fence_in_flight = false;
    }
    if (st.cmd_pool) {
        dd->destroy_cmd_pool(dd->device, st.cmd_pool, nullptr);
        st.cmd_pool = VK_NULL_HANDLE;
        st.cmd_buf = VK_NULL_HANDLE;
        st.cmd_pool_family = UINT32_MAX;
    }
    VkCommandPoolCreateInfo cpci{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    cpci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    cpci.queueFamilyIndex = qf;
    if (dd->create_cmd_pool(dd->device, &cpci, nullptr, &st.cmd_pool) != VK_SUCCESS) {
        return false;
    }
    VkCommandBufferAllocateInfo cbai{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    cbai.commandPool = st.cmd_pool;
    cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    cbai.commandBufferCount = 1;
    if (dd->alloc_cmd_bufs(dd->device, &cbai, &st.cmd_buf) != VK_SUCCESS) {
        dd->destroy_cmd_pool(dd->device, st.cmd_pool, nullptr);
        st.cmd_pool = VK_NULL_HANDLE;
        return false;
    }
    st.cmd_pool_family = qf;
    return true;
}

void CleanupSwapchain(DeviceData* dd, SwapchainState& st) {
    std::lock_guard<std::mutex> lk(st.mu);
    if (dd->device_wait_idle) {
        dd->device_wait_idle(dd->device);
        st.fence_in_flight = false;
    } else if (st.fence_in_flight && st.fence) {
        dd->wait_fences(dd->device, 1, &st.fence, VK_TRUE, UINT64_MAX);
        st.fence_in_flight = false;
    }
    if (dd->destroy_semaphore) {
        for (VkSemaphore sem : st.copy_done_sems) {
            if (sem != VK_NULL_HANDLE) {
                dd->destroy_semaphore(dd->device, sem, nullptr);
            }
        }
    }
    st.copy_done_sems.clear();
    if (st.fence) {
        dd->destroy_fence(dd->device, st.fence, nullptr);
        st.fence = VK_NULL_HANDLE;
    }
    if (st.cmd_pool) {
        dd->destroy_cmd_pool(dd->device, st.cmd_pool, nullptr);
        st.cmd_pool = VK_NULL_HANDLE;
        st.cmd_buf = VK_NULL_HANDLE;
    }
    if (st.staging_mapped) {
        dd->unmap_mem(dd->device, st.staging_mem);
        st.staging_mapped = nullptr;
    }
    if (st.staging_buf) {
        dd->destroy_buffer(dd->device, st.staging_buf, nullptr);
        st.staging_buf = VK_NULL_HANDLE;
    }
    if (st.staging_mem) {
        dd->free_mem(dd->device, st.staging_mem, nullptr);
        st.staging_mem = VK_NULL_HANDLE;
    }
}

VKAPI_ATTR VkResult VKAPI_CALL Hook_vkCreateInstance(
    const VkInstanceCreateInfo* pCreateInfo, const VkAllocationCallbacks* pAllocator, VkInstance* pInstance) {
    auto* layer_info = reinterpret_cast<VkLayerInstanceCreateInfo*>(const_cast<void*>(pCreateInfo->pNext));
    while (layer_info && (layer_info->sType != VK_STRUCTURE_TYPE_LOADER_INSTANCE_CREATE_INFO ||
                          layer_info->function != VK_LAYER_LINK_INFO)) {
        layer_info = reinterpret_cast<VkLayerInstanceCreateInfo*>(const_cast<void*>(layer_info->pNext));
    }
    if (!layer_info) return VK_ERROR_INITIALIZATION_FAILED;

    PFN_vkGetInstanceProcAddr gipa = layer_info->u.pLayerInfo->pfnNextGetInstanceProcAddr;
    layer_info->u.pLayerInfo = layer_info->u.pLayerInfo->pNext;

    auto create_fn = reinterpret_cast<PFN_vkCreateInstance>(gipa(VK_NULL_HANDLE, "vkCreateInstance"));
    VkResult res = create_fn(pCreateInfo, pAllocator, pInstance);
    if (res != VK_SUCCESS) return res;

    auto* id = new InstanceData{};
    id->instance = *pInstance;
    id->get_instance_proc_addr = gipa;
    id->destroy_instance = reinterpret_cast<PFN_vkDestroyInstance>(gipa(*pInstance, "vkDestroyInstance"));
    id->get_phys_mem_props = reinterpret_cast<PFN_vkGetPhysicalDeviceMemoryProperties>(
        gipa(*pInstance, "vkGetPhysicalDeviceMemoryProperties"));

    std::lock_guard<std::mutex> lk(g_mu);
    g_instances[DispatchKey(*pInstance)] = id;
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL Hook_vkDestroyInstance(VkInstance instance, const VkAllocationCallbacks* pAllocator) {
    InstanceData* id = nullptr;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        auto it = g_instances.find(DispatchKey(instance));
        if (it != g_instances.end()) {
            id = it->second;
            g_instances.erase(it);
        }
    }
    if (id) {
        id->destroy_instance(instance, pAllocator);
        delete id;
    }
}

VKAPI_ATTR VkResult VKAPI_CALL Hook_vkCreateDevice(
    VkPhysicalDevice physicalDevice, const VkDeviceCreateInfo* pCreateInfo,
    const VkAllocationCallbacks* pAllocator, VkDevice* pDevice) {
    auto* layer_info = reinterpret_cast<VkLayerDeviceCreateInfo*>(const_cast<void*>(pCreateInfo->pNext));
    while (layer_info && (layer_info->sType != VK_STRUCTURE_TYPE_LOADER_DEVICE_CREATE_INFO ||
                          layer_info->function != VK_LAYER_LINK_INFO)) {
        layer_info = reinterpret_cast<VkLayerDeviceCreateInfo*>(const_cast<void*>(layer_info->pNext));
    }
    if (!layer_info) return VK_ERROR_INITIALIZATION_FAILED;

    PFN_vkGetInstanceProcAddr gipa = layer_info->u.pLayerInfo->pfnNextGetInstanceProcAddr;
    PFN_vkGetDeviceProcAddr gdpa = layer_info->u.pLayerInfo->pfnNextGetDeviceProcAddr;
    layer_info->u.pLayerInfo = layer_info->u.pLayerInfo->pNext;

    auto create_fn = reinterpret_cast<PFN_vkCreateDevice>(gipa(VK_NULL_HANDLE, "vkCreateDevice"));
    VkResult res = create_fn(physicalDevice, pCreateInfo, pAllocator, pDevice);
    if (res != VK_SUCCESS) return res;

    auto* dd = new DeviceData{};
    dd->device = *pDevice;
    dd->phys_device = physicalDevice;
    dd->default_queue_family =
        (pCreateInfo->queueCreateInfoCount > 0) ? pCreateInfo->pQueueCreateInfos[0].queueFamilyIndex : 0;
    dd->get_device_proc_addr = gdpa;
    auto load = [&](const char* name) { return gdpa(*pDevice, name); };
    dd->destroy_device = reinterpret_cast<PFN_vkDestroyDevice>(load("vkDestroyDevice"));
    dd->device_wait_idle = reinterpret_cast<PFN_vkDeviceWaitIdle>(load("vkDeviceWaitIdle"));
    dd->get_device_queue = reinterpret_cast<PFN_vkGetDeviceQueue>(load("vkGetDeviceQueue"));
    dd->get_device_queue2 = reinterpret_cast<PFN_vkGetDeviceQueue2>(load("vkGetDeviceQueue2"));
    dd->create_swapchain = reinterpret_cast<PFN_vkCreateSwapchainKHR>(load("vkCreateSwapchainKHR"));
    dd->destroy_swapchain = reinterpret_cast<PFN_vkDestroySwapchainKHR>(load("vkDestroySwapchainKHR"));
    dd->get_swapchain_images = reinterpret_cast<PFN_vkGetSwapchainImagesKHR>(load("vkGetSwapchainImagesKHR"));
    dd->queue_present = reinterpret_cast<PFN_vkQueuePresentKHR>(load("vkQueuePresentKHR"));
    dd->create_buffer = reinterpret_cast<PFN_vkCreateBuffer>(load("vkCreateBuffer"));
    dd->destroy_buffer = reinterpret_cast<PFN_vkDestroyBuffer>(load("vkDestroyBuffer"));
    dd->get_buffer_mem_req = reinterpret_cast<PFN_vkGetBufferMemoryRequirements>(load("vkGetBufferMemoryRequirements"));
    dd->alloc_mem = reinterpret_cast<PFN_vkAllocateMemory>(load("vkAllocateMemory"));
    dd->free_mem = reinterpret_cast<PFN_vkFreeMemory>(load("vkFreeMemory"));
    dd->bind_buffer_mem = reinterpret_cast<PFN_vkBindBufferMemory>(load("vkBindBufferMemory"));
    dd->map_mem = reinterpret_cast<PFN_vkMapMemory>(load("vkMapMemory"));
    dd->unmap_mem = reinterpret_cast<PFN_vkUnmapMemory>(load("vkUnmapMemory"));
    dd->create_cmd_pool = reinterpret_cast<PFN_vkCreateCommandPool>(load("vkCreateCommandPool"));
    dd->destroy_cmd_pool = reinterpret_cast<PFN_vkDestroyCommandPool>(load("vkDestroyCommandPool"));
    dd->alloc_cmd_bufs = reinterpret_cast<PFN_vkAllocateCommandBuffers>(load("vkAllocateCommandBuffers"));
    dd->reset_cmd_buf = reinterpret_cast<PFN_vkResetCommandBuffer>(load("vkResetCommandBuffer"));
    dd->begin_cmd_buf = reinterpret_cast<PFN_vkBeginCommandBuffer>(load("vkBeginCommandBuffer"));
    dd->end_cmd_buf = reinterpret_cast<PFN_vkEndCommandBuffer>(load("vkEndCommandBuffer"));
    dd->cmd_barrier = reinterpret_cast<PFN_vkCmdPipelineBarrier>(load("vkCmdPipelineBarrier"));
    dd->cmd_copy_img_to_buf = reinterpret_cast<PFN_vkCmdCopyImageToBuffer>(load("vkCmdCopyImageToBuffer"));
    dd->queue_submit = reinterpret_cast<PFN_vkQueueSubmit>(load("vkQueueSubmit"));
    dd->create_fence = reinterpret_cast<PFN_vkCreateFence>(load("vkCreateFence"));
    dd->destroy_fence = reinterpret_cast<PFN_vkDestroyFence>(load("vkDestroyFence"));
    dd->wait_fences = reinterpret_cast<PFN_vkWaitForFences>(load("vkWaitForFences"));
    dd->reset_fences = reinterpret_cast<PFN_vkResetFences>(load("vkResetFences"));
    dd->create_semaphore = reinterpret_cast<PFN_vkCreateSemaphore>(load("vkCreateSemaphore"));
    dd->destroy_semaphore = reinterpret_cast<PFN_vkDestroySemaphore>(load("vkDestroySemaphore"));

    std::lock_guard<std::mutex> lk(g_mu);
    auto it = g_instances.find(DispatchKey(physicalDevice));
    if (it != g_instances.end()) dd->inst = it->second;
    g_devices[DispatchKey(*pDevice)] = dd;
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL Hook_vkGetDeviceQueue(
    VkDevice device, uint32_t queueFamilyIndex, uint32_t queueIndex, VkQueue* pQueue) {
    DeviceData* dd = nullptr;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        auto it = g_devices.find(DispatchKey(device));
        if (it != g_devices.end()) dd = it->second;
    }
    if (!dd || !dd->get_device_queue) return;
    dd->get_device_queue(device, queueFamilyIndex, queueIndex, pQueue);
    if (pQueue && *pQueue != VK_NULL_HANDLE) {
        std::lock_guard<std::mutex> lk(g_mu);
        dd->queue_families[*pQueue] = queueFamilyIndex;
    }
}

VKAPI_ATTR void VKAPI_CALL Hook_vkGetDeviceQueue2(
    VkDevice device, const VkDeviceQueueInfo2* pQueueInfo, VkQueue* pQueue) {
    DeviceData* dd = nullptr;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        auto it = g_devices.find(DispatchKey(device));
        if (it != g_devices.end()) dd = it->second;
    }
    if (!dd || !dd->get_device_queue2) return;
    dd->get_device_queue2(device, pQueueInfo, pQueue);
    if (pQueueInfo && pQueue && *pQueue != VK_NULL_HANDLE) {
        std::lock_guard<std::mutex> lk(g_mu);
        dd->queue_families[*pQueue] = pQueueInfo->queueFamilyIndex;
    }
}

VKAPI_ATTR void VKAPI_CALL Hook_vkDestroyDevice(VkDevice device, const VkAllocationCallbacks* pAllocator) {
    DeviceData* dd = nullptr;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        auto it = g_devices.find(DispatchKey(device));
        if (it != g_devices.end()) {
            dd = it->second;
            g_devices.erase(it);
        }
    }
    if (dd) {
        for (auto& kv : dd->swapchains) {
            if (kv.second) CleanupSwapchain(dd, *kv.second);
        }
        dd->swapchains.clear();
        dd->destroy_device(device, pAllocator);
        delete dd;
    }
}

VKAPI_ATTR VkResult VKAPI_CALL Hook_vkCreateSwapchainKHR(
    VkDevice device, const VkSwapchainCreateInfoKHR* pCreateInfo,
    const VkAllocationCallbacks* pAllocator, VkSwapchainKHR* pSwapchain) {
    DeviceData* dd = nullptr;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        auto it = g_devices.find(DispatchKey(device));
        if (it != g_devices.end()) dd = it->second;
    }
    if (!dd) return VK_ERROR_DEVICE_LOST;

    VkSwapchainCreateInfoKHR mod = *pCreateInfo;
    const bool active = IsVrCompositorProcess();
    if (active) {
        mod.imageUsage |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    }

    VkResult res = dd->create_swapchain(device, &mod, pAllocator, pSwapchain);
    if (res != VK_SUCCESS || !active || !dd->inst) return res;

    auto st = std::make_shared<SwapchainState>();
    st->width = mod.imageExtent.width;
    st->height = mod.imageExtent.height;
    st->format = mod.imageFormat;
    uint32_t count = 0;
    dd->get_swapchain_images(device, *pSwapchain, &count, nullptr);
    st->images.resize(count);
    dd->get_swapchain_images(device, *pSwapchain, &count, st->images.data());

    if (IsSupported4BppFormat(st->format)) {
        st->staging_size = static_cast<size_t>(st->width) * st->height * 4;
        if (st->staging_size > 0 && st->staging_size <= kShmSlotCapacity) {
            VkBufferCreateInfo bci{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
            bci.size = st->staging_size;
            bci.usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
            bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
            if (dd->create_buffer(device, &bci, nullptr, &st->staging_buf) == VK_SUCCESS) {
                VkMemoryRequirements req{};
                dd->get_buffer_mem_req(device, st->staging_buf, &req);
                uint32_t mem_idx = FindHostVisibleMemType(dd, req.memoryTypeBits);
                if (mem_idx != UINT32_MAX) {
                    VkMemoryAllocateInfo mai{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
                    mai.allocationSize = req.size;
                    mai.memoryTypeIndex = mem_idx;
                    if (dd->alloc_mem(device, &mai, nullptr, &st->staging_mem) == VK_SUCCESS) {
                        if (dd->bind_buffer_mem(device, st->staging_buf, st->staging_mem, 0) == VK_SUCCESS) {
                            dd->map_mem(device, st->staging_mem, 0, st->staging_size, 0, &st->staging_mapped);
                        }
                    }
                }
            }
            VkFenceCreateInfo fci{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
            dd->create_fence(device, &fci, nullptr, &st->fence);
            if (dd->create_semaphore && !st->images.empty()) {
                st->copy_done_sems.resize(st->images.size(), VK_NULL_HANDLE);
                VkSemaphoreCreateInfo sci{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
                for (size_t i = 0; i < st->images.size(); ++i) {
                    dd->create_semaphore(device, &sci, nullptr, &st->copy_done_sems[i]);
                }
            }
        }
    }

    std::lock_guard<std::mutex> lk(g_mu);
    dd->swapchains[*pSwapchain] = std::move(st);
    return VK_SUCCESS;
}

VKAPI_ATTR void VKAPI_CALL Hook_vkDestroySwapchainKHR(
    VkDevice device, VkSwapchainKHR swapchain, const VkAllocationCallbacks* pAllocator) {
    DeviceData* dd = nullptr;
    std::shared_ptr<SwapchainState> st;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        auto dit = g_devices.find(DispatchKey(device));
        if (dit != g_devices.end()) {
            dd = dit->second;
            auto it = dd->swapchains.find(swapchain);
            if (it != dd->swapchains.end()) {
                st = std::move(it->second);
                dd->swapchains.erase(it);
            }
        }
    }
    if (dd && st) CleanupSwapchain(dd, *st);
    if (dd) dd->destroy_swapchain(device, swapchain, pAllocator);
}

VKAPI_ATTR VkResult VKAPI_CALL Hook_vkQueuePresentKHR(VkQueue queue, const VkPresentInfoKHR* pPresentInfo) {
    DeviceData* dd = nullptr;
    std::shared_ptr<SwapchainState> st;
    uint32_t present_qf = 0;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        auto dit = g_devices.find(DispatchKey(queue));
        if (dit != g_devices.end()) {
            dd = dit->second;
            auto qit = dd->queue_families.find(queue);
            present_qf = (qit != dd->queue_families.end()) ? qit->second : dd->default_queue_family;
            if (IsVrCompositorProcess() && pPresentInfo && pPresentInfo->swapchainCount > 0) {
                auto sit = dd->swapchains.find(pPresentInfo->pSwapchains[0]);
                if (sit != dd->swapchains.end()) st = sit->second;
            }
        }
    }
    if (!dd) return VK_ERROR_DEVICE_LOST;

    bool chained_semaphore = false;
    VkSemaphore signal_sem = VK_NULL_HANDLE;

    if (st && pPresentInfo && pPresentInfo->swapchainCount > 0) {
        uint32_t img_idx = pPresentInfo->pImageIndices[0];
        std::lock_guard<std::mutex> slk(st->mu);
        VkSemaphore sem = (img_idx < st->copy_done_sems.size()) ? st->copy_done_sems[img_idx] : VK_NULL_HANDLE;
        const bool can_chain_sem = (pPresentInfo->waitSemaphoreCount == 0 || sem != VK_NULL_HANDLE);
        if (st->staging_mapped && st->fence && img_idx < st->images.size() && can_chain_sem &&
            EnsureCmdPoolForFamily(dd, *st, present_qf)) {
            if (st->fence_in_flight) {
                dd->wait_fences(dd->device, 1, &st->fence, VK_TRUE, UINT64_MAX);
                st->fence_in_flight = false;
            }

            VkImage img = st->images[img_idx];
            dd->reset_fences(dd->device, 1, &st->fence);
            dd->reset_cmd_buf(st->cmd_buf, 0);
            VkCommandBufferBeginInfo bi{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
            bi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
            dd->begin_cmd_buf(st->cmd_buf, &bi);

            VkImageMemoryBarrier to_src{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
            to_src.oldLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
            to_src.newLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
            to_src.srcAccessMask = VK_ACCESS_MEMORY_WRITE_BIT | VK_ACCESS_MEMORY_READ_BIT;
            to_src.dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
            to_src.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            to_src.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            to_src.image = img;
            to_src.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
            dd->cmd_barrier(st->cmd_buf, VK_PIPELINE_STAGE_ALL_COMMANDS_BIT,
                            VK_PIPELINE_STAGE_TRANSFER_BIT, 0, 0, nullptr, 0, nullptr, 1, &to_src);

            VkBufferImageCopy region{};
            region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            region.imageExtent = {st->width, st->height, 1};
            dd->cmd_copy_img_to_buf(st->cmd_buf, img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                    st->staging_buf, 1, &region);

            VkImageMemoryBarrier to_present{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
            to_present.oldLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
            to_present.newLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
            to_present.srcAccessMask = VK_ACCESS_TRANSFER_READ_BIT;
            to_present.dstAccessMask = VK_ACCESS_MEMORY_READ_BIT;
            to_present.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            to_present.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
            to_present.image = img;
            to_present.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
            dd->cmd_barrier(st->cmd_buf, VK_PIPELINE_STAGE_TRANSFER_BIT,
                            VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, 0, 0, nullptr, 0, nullptr, 1, &to_present);

            dd->end_cmd_buf(st->cmd_buf);

            std::vector<VkPipelineStageFlags> wait_stages(
                pPresentInfo->waitSemaphoreCount, VK_PIPELINE_STAGE_TRANSFER_BIT);
            VkSubmitInfo si{VK_STRUCTURE_TYPE_SUBMIT_INFO};
            si.waitSemaphoreCount = pPresentInfo->waitSemaphoreCount;
            si.pWaitSemaphores = pPresentInfo->pWaitSemaphores;
            si.pWaitDstStageMask = wait_stages.empty() ? nullptr : wait_stages.data();
            si.commandBufferCount = 1;
            si.pCommandBuffers = &st->cmd_buf;
            if (sem != VK_NULL_HANDLE) {
                si.signalSemaphoreCount = 1;
                si.pSignalSemaphores = &sem;
            }

            if (dd->queue_submit(queue, 1, &si, st->fence) == VK_SUCCESS) {
                st->fence_in_flight = true;
                if (sem != VK_NULL_HANDLE) {
                    chained_semaphore = true;
                    signal_sem = sem;
                }
                if (dd->wait_fences(dd->device, 1, &st->fence, VK_TRUE, 50'000'000ULL) == VK_SUCCESS) {
                    st->fence_in_flight = false;
                    if (uint8_t* shm = EnsureShm()) {
                        auto* hdr = reinterpret_cast<ShmFrameHeader*>(shm);
                        hdr->magic = kShmMagic;
                        hdr->version = 1;
                        uint64_t s = (hdr->seq.load(std::memory_order_relaxed) + 1ULL) & ~1ULL;
                        hdr->seq.store(s + 1, std::memory_order_release); // odd = writing
                        std::atomic_thread_fence(std::memory_order_release);
                        hdr->width = st->width;
                        hdr->height = st->height;
                        hdr->stride = st->width * 4;
                        hdr->format = (st->format == VK_FORMAT_B8G8R8A8_UNORM ||
                                       st->format == VK_FORMAT_B8G8R8A8_SRGB) ? 2u : 1u;
                        hdr->timestamp_ns = NowNs();
                        std::memcpy(shm + kShmHeaderSize, st->staging_mapped, st->staging_size);
                        hdr->seq.store(s + 2, std::memory_order_release); // even = stable
                    }
                }
            }
        }
    }

    if (chained_semaphore) {
        VkPresentInfoKHR mod_present = *pPresentInfo;
        mod_present.waitSemaphoreCount = 1;
        mod_present.pWaitSemaphores = &signal_sem;
        return dd->queue_present(queue, &mod_present);
    }
    return dd->queue_present(queue, pPresentInfo);
}

} // namespace

extern "C" {

VK_LAYER_EXPORT PFN_vkVoidFunction VKAPI_CALL pico_vkGetDeviceProcAddr(VkDevice device, const char* pName) {
    if (std::strcmp(pName, "vkGetDeviceProcAddr") == 0) return reinterpret_cast<PFN_vkVoidFunction>(pico_vkGetDeviceProcAddr);
    if (std::strcmp(pName, "vkDestroyDevice") == 0) return reinterpret_cast<PFN_vkVoidFunction>(Hook_vkDestroyDevice);
    if (std::strcmp(pName, "vkGetDeviceQueue") == 0) return reinterpret_cast<PFN_vkVoidFunction>(Hook_vkGetDeviceQueue);
    if (std::strcmp(pName, "vkGetDeviceQueue2") == 0) return reinterpret_cast<PFN_vkVoidFunction>(Hook_vkGetDeviceQueue2);
    if (std::strcmp(pName, "vkCreateSwapchainKHR") == 0) return reinterpret_cast<PFN_vkVoidFunction>(Hook_vkCreateSwapchainKHR);
    if (std::strcmp(pName, "vkDestroySwapchainKHR") == 0) return reinterpret_cast<PFN_vkVoidFunction>(Hook_vkDestroySwapchainKHR);
    if (std::strcmp(pName, "vkQueuePresentKHR") == 0) return reinterpret_cast<PFN_vkVoidFunction>(Hook_vkQueuePresentKHR);

    DeviceData* dd = nullptr;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        auto it = g_devices.find(DispatchKey(device));
        if (it != g_devices.end()) dd = it->second;
    }
    return dd ? dd->get_device_proc_addr(device, pName) : nullptr;
}

VK_LAYER_EXPORT PFN_vkVoidFunction VKAPI_CALL pico_vkGetInstanceProcAddr(VkInstance instance, const char* pName) {
    if (std::strcmp(pName, "vkGetInstanceProcAddr") == 0) return reinterpret_cast<PFN_vkVoidFunction>(pico_vkGetInstanceProcAddr);
    if (std::strcmp(pName, "vkCreateInstance") == 0) return reinterpret_cast<PFN_vkVoidFunction>(Hook_vkCreateInstance);
    if (std::strcmp(pName, "vkDestroyInstance") == 0) return reinterpret_cast<PFN_vkVoidFunction>(Hook_vkDestroyInstance);
    if (std::strcmp(pName, "vkCreateDevice") == 0) return reinterpret_cast<PFN_vkVoidFunction>(Hook_vkCreateDevice);
    if (std::strcmp(pName, "vkGetDeviceProcAddr") == 0) return reinterpret_cast<PFN_vkVoidFunction>(pico_vkGetDeviceProcAddr);

    InstanceData* id = nullptr;
    {
        std::lock_guard<std::mutex> lk(g_mu);
        auto it = g_instances.find(DispatchKey(instance));
        if (it != g_instances.end()) id = it->second;
    }
    return id ? id->get_instance_proc_addr(instance, pName) : nullptr;
}

VK_LAYER_EXPORT VkResult VKAPI_CALL vkNegotiateLoaderLayerInterfaceVersion(VkNegotiateLayerInterface* pVersionStruct) {
    if (!pVersionStruct || pVersionStruct->sType != LAYER_NEGOTIATE_INTERFACE_STRUCT) {
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    pVersionStruct->loaderLayerInterfaceVersion = 2;
    pVersionStruct->pfnGetInstanceProcAddr = pico_vkGetInstanceProcAddr;
    pVersionStruct->pfnGetDeviceProcAddr = pico_vkGetDeviceProcAddr;
    pVersionStruct->pfnGetPhysicalDeviceProcAddr = nullptr;
    return VK_SUCCESS;
}

} // extern "C"
