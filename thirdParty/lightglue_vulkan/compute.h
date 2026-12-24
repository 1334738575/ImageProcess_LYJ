#pragma once

#include "runtime.h"
#include <vulkan/vulkan.hpp>

#include <array>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace lgvk {

using uint = uint32_t;
namespace fs = std::filesystem;

inline std::vector<uint> readWords(const fs::path& path) {
    std::ifstream file(path, std::ios::binary | std::ios::ate);
    const auto bytes = file.tellg();
    if (bytes <= 0 || bytes % 4 != 0 || bytes > 128 * 1024 * 1024)
        throw std::runtime_error("Missing or invalid file: " + path.u8string());
    std::vector<uint> words(size_t(bytes) / 4);
    file.seekg(0);
    if (!file.read(reinterpret_cast<char*>(words.data()), bytes))
        throw std::runtime_error("Could not read " + path.u8string());
    return words;
}

// Mirrors shaders/common.glsl. All offsets and strides are in vec4 units.
struct Params {
    uint src = 0, dst = 0, aux = 0, weight = 0;
    uint rows = 0, cols = 0, stride = 0, mode = 0;
    uint query = 0, key = 0, keys = 0, pitch = 0;
    uint meta = 0, result = 0, token = 0, scratch = 0;
};
static_assert(sizeof(Params) == 64);

struct Vec4 { float x, y, z, w; };
static_assert(sizeof(Vec4) == 16);

struct Buffer {
    vk::UniqueDeviceMemory memory;
    vk::UniqueBuffer handle;
    vk::DeviceSize bytes = 0;
    Vec4* mapped = nullptr;
};

enum class Model { LightGlue, SuperPoint, XFeat, Mnn64, Aliked, Guided, Ransac };
enum Kernel { Position, Linear, Rotary, Similarity, Softmax, Context, Norm,
              Confidence, Gather, Assignment, FirstConv, Convolution, Detect,
              Normalize, Suppress, Sample, XFirst, XConv, XFuse, XUnfold, XMaps,
              XSuppress, XSample, XMatch, XBest, XGuided, AConv, APool, AFuse,
              ASample, ADesc, XScore, KernelCount };
inline constexpr uint maxPoints = 8192;
inline constexpr uint divideUp(uint n, uint d) { return (n + d - 1) / d; }

class Compute {
    vk::UniqueInstance instance;
    vk::PhysicalDevice physical;
    uint family = 0;
    vk::UniqueDevice device;
    vk::Queue queue;
    vk::UniqueCommandPool pool;
    vk::CommandBuffer cmd;
    vk::UniqueFence fence;
    vk::UniqueDescriptorSetLayout layout;
    vk::UniqueDescriptorPool descriptors;
    vk::DescriptorSet set;
    vk::UniquePipelineLayout pipelineLayout;
    std::array<vk::UniquePipeline, KernelCount> pipelines;
    Buffer weights, work, scores, staging;

    void selectDevice() {
        int highest = -1;
        for (auto gpu : instance->enumeratePhysicalDevices()) {
            auto properties = gpu.getProperties();
            auto queues = gpu.getQueueFamilyProperties();
            for (uint i = 0; i < queues.size(); ++i) {
                if (!(queues[i].queueFlags & vk::QueueFlagBits::eCompute)) continue;
                int priority = 1;
                if (properties.deviceType == vk::PhysicalDeviceType::eDiscreteGpu) priority = 3;
                if (properties.deviceType == vk::PhysicalDeviceType::eIntegratedGpu) priority = 2;
                if (priority > highest) {
                    highest = priority;
                    physical = gpu;
                    family = i;
                    name = properties.deviceName.data();
                }
                break;
            }
        }
        if (!physical) throw std::runtime_error("No Vulkan compute device found");
        float priority = 1.0f;
        vk::DeviceQueueCreateInfo queueInfo({}, family, 1, &priority);
        vk::DeviceCreateInfo deviceInfo({}, 1, &queueInfo);
        const char* subset = "VK_KHR_portability_subset";
        for (const auto& ext : physical.enumerateDeviceExtensionProperties()) {
            if (std::strcmp(ext.extensionName.data(), subset) == 0) {
                deviceInfo.enabledExtensionCount = 1;
                deviceInfo.ppEnabledExtensionNames = &subset;
            }
        }
        device = physical.createDeviceUnique(deviceInfo);
        queue = device->getQueue(family, 0);
    }

    Buffer allocate(vk::DeviceSize bytes, bool host = false) {
        using Usage = vk::BufferUsageFlagBits;
        using Memory = vk::MemoryPropertyFlagBits;
        auto usage = Usage::eTransferSrc | Usage::eTransferDst;
        if (!host) {
            if (bytes > physical.getProperties().limits.maxStorageBufferRange)
                throw std::runtime_error("Vulkan storage buffer limit exceeded");
            usage |= Usage::eStorageBuffer;
        }
        Buffer buffer;
        buffer.bytes = bytes;
        buffer.handle = device->createBufferUnique(vk::BufferCreateInfo({}, bytes, usage));
        const auto req = device->getBufferMemoryRequirements(*buffer.handle);
        const auto properties = physical.getMemoryProperties();
        const vk::MemoryPropertyFlags required = host
            ? Memory::eHostCoherent | Memory::eHostVisible : Memory::eDeviceLocal;
        uint type = properties.memoryTypeCount;
        for (uint i = 0; i < properties.memoryTypeCount; ++i) {
            const auto flags = properties.memoryTypes[i].propertyFlags;
            if (!(req.memoryTypeBits & (1u << i)) || (flags & required) != required) continue;
            type = i;
            if (!host || (flags & Memory::eHostCached)) break;
        }
        if (type == properties.memoryTypeCount)
            throw std::runtime_error("No compatible Vulkan buffer memory");
        buffer.memory = device->allocateMemoryUnique(vk::MemoryAllocateInfo(req.size, type));
        device->bindBufferMemory(*buffer.handle, *buffer.memory, 0);
        if (host)
            buffer.mapped = static_cast<Vec4*>(device->mapMemory(*buffer.memory, 0, bytes));
        return buffer;
    }

    void bindBuffers() {
        std::array<vk::DescriptorBufferInfo, 3> infos{};
        std::array<vk::WriteDescriptorSet, 3> writes{};
        const Buffer* buffers[] = {&weights, &work, &scores};
        for (uint i = 0; i < 3; ++i) {
            infos[i] = vk::DescriptorBufferInfo(*buffers[i]->handle, 0, buffers[i]->bytes);
            writes[i] = vk::WriteDescriptorSet(set, i, 0, 1, vk::DescriptorType::eStorageBuffer,
                                               nullptr, &infos[i]);
        }
        device->updateDescriptorSets(writes, {});
    }

    void barrier(vk::PipelineStageFlags before, vk::AccessFlags writes,
                 vk::PipelineStageFlags after, vk::AccessFlags reads) {
        cmd.pipelineBarrier(before, after, {}, vk::MemoryBarrier(writes, reads), {}, {});
    }

public:
    std::string name;

    explicit Compute(const fs::path& directory, Model model = Model::LightGlue) {
        vk::ApplicationInfo app("LightGlue", 1, nullptr, 0, VK_API_VERSION_1_0);
        vk::InstanceCreateInfo info({}, &app);
#ifdef VK_KHR_portability_enumeration
        std::vector<const char*> extensions;
        for (const auto& ext : vk::enumerateInstanceExtensionProperties()) {
            if (std::strcmp(ext.extensionName.data(), VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME) == 0) {
                extensions.push_back(VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME);
                info.flags |= vk::InstanceCreateFlagBits::eEnumeratePortabilityKHR;
            }
            if (std::strcmp(ext.extensionName.data(), VK_KHR_GET_PHYSICAL_DEVICE_PROPERTIES_2_EXTENSION_NAME) == 0)
                extensions.push_back(VK_KHR_GET_PHYSICAL_DEVICE_PROPERTIES_2_EXTENSION_NAME);
        }
        info.setPEnabledExtensionNames(extensions);
#endif
        instance = vk::createInstanceUnique(info);
        selectDevice();
        pool = device->createCommandPoolUnique(vk::CommandPoolCreateInfo({}, family));
        cmd = device->allocateCommandBuffers({*pool, vk::CommandBufferLevel::ePrimary, 1})[0];
        fence = device->createFenceUnique({});

        constexpr auto storage = vk::DescriptorType::eStorageBuffer;
        constexpr auto compute = vk::ShaderStageFlagBits::eCompute;
        std::array<vk::DescriptorSetLayoutBinding, 3> bindings;
        for (uint i = 0; i < bindings.size(); ++i)
            bindings[i] = vk::DescriptorSetLayoutBinding(i, storage, 1, compute);
        layout = device->createDescriptorSetLayoutUnique({{}, bindings});
        vk::DescriptorPoolSize poolSize(storage, 3);
        descriptors = device->createDescriptorPoolUnique({{}, 1, 1, &poolSize});
        set = device->allocateDescriptorSets({*descriptors, 1, &*layout})[0];
        vk::PushConstantRange range(compute, 0, sizeof(Params));
        pipelineLayout = device->createPipelineLayoutUnique({{}, 1, &*layout, 1, &range});

        const char* names[] = {"position", "linear", "rotary", "similarity", "softmax",
                               "context", "norm", "confidence", "gather", "assignment",
                               "first_conv", "conv", "detect", "normalize", "suppress", "sample",
                               "xfirst", "xconv", "xfuse", "xunfold", "xmaps", "xsuppress",
                               "xsample", "xmatch", "xbest", "xguided", "aconv", "apool",
                               "afuse", "asample", "adesc", "xscore"};
        static_assert(sizeof(names) / sizeof(names[0]) == KernelCount);
        const Kernel first[] = {Position, FirstConv, XFirst, XMatch, AConv, XMatch, XScore};
        const Kernel end[] = {FirstConv, XFirst, XGuided, XGuided, XScore, AConv, KernelCount};
        const auto index = static_cast<size_t>(model);
        for (uint i = first[index]; i < end[index]; ++i) {
            auto code = readWords(directory / (std::string(names[i]) + ".spv"));
            auto module = device->createShaderModuleUnique({{}, code.size() * 4, code.data()});
            vk::PipelineShaderStageCreateInfo stage({}, compute, *module, "main");
            pipelines[i] = device->createComputePipelineUnique({}, {{}, stage, *pipelineLayout}).value;
        }
        // MNN shares the pipeline layout but never reads the model binding.
        if (model == Model::Mnn64 || model == Model::Guided || model == Model::Ransac)
            weights = allocate(sizeof(Vec4));
    }

    Buffer uploadBuffer(const void* source, size_t bytes) {
        auto result = allocate(bytes);
        auto upload = allocate(bytes, true);
        std::memcpy(upload.mapped, source, bytes);
        device->resetCommandPool(*pool);
        cmd.begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        cmd.copyBuffer(*upload.handle, *result.handle, vk::BufferCopy(0, 0, bytes));
        using Access = vk::AccessFlagBits;
        using Stage = vk::PipelineStageFlagBits;
        barrier(Stage::eTransfer, Access::eTransferWrite, Stage::eComputeShader | Stage::eTransfer,
                Access::eShaderRead | Access::eTransferRead);
        finish();
        return result;
    }

    void uploadWeights(const void* source, size_t bytes) {
        weights = uploadBuffer(source, bytes);
    }

    void reserve(uint workSize, uint scoreSize, uint hostSize) {
        if (work.bytes >= workSize && scores.bytes >= scoreSize && staging.bytes >= hostSize)
            return;
        Buffer newWork, newScores, newStaging;
        if (work.bytes < workSize) newWork = allocate(workSize);
        if (scores.bytes < scoreSize) newScores = allocate(scoreSize);
        if (staging.bytes < hostSize) newStaging = allocate(hostSize, true);
        if (newWork.handle) std::swap(work, newWork);
        if (newScores.handle) std::swap(scores, newScores);
        if (newStaging.handle) std::swap(staging, newStaging);
        bindBuffers();
    }

    Vec4* host() { return staging.mapped; }

    uint storageLimit() const { return physical.getProperties().limits.maxStorageBufferRange; }

    void begin() {
        device->resetCommandPool(*pool);
        cmd.begin({vk::CommandBufferUsageFlagBits::eOneTimeSubmit});
        cmd.bindDescriptorSets(vk::PipelineBindPoint::eCompute, *pipelineLayout, 0, set, {});
    }

    void upload(uint offset, uint count, bool secondary = false) {
        cmd.copyBuffer(*staging.handle, *(secondary ? scores : work).handle,
                       vk::BufferCopy(0, offset * sizeof(Vec4), count * sizeof(Vec4)));
        transferBarrier();
    }

    void copyToWork(const Buffer& source, uint offset, vk::DeviceSize bytes = 0) {
        cmd.copyBuffer(*source.handle, *work.handle,
                       vk::BufferCopy(0, offset * sizeof(Vec4), bytes ? bytes : source.bytes));
    }

    void transferBarrier() {
        using Access = vk::AccessFlagBits;
        barrier(vk::PipelineStageFlagBits::eTransfer, Access::eTransferWrite,
                vk::PipelineStageFlagBits::eComputeShader, Access::eShaderRead | Access::eShaderWrite);
    }

    void download(uint offset, uint count, bool secondary = false) {
        using Access = vk::AccessFlagBits;
        using Stage = vk::PipelineStageFlagBits;
        barrier(Stage::eComputeShader | Stage::eTransfer, Access::eShaderWrite | Access::eTransferRead,
                Stage::eTransfer, Access::eTransferRead | Access::eTransferWrite);
        cmd.copyBuffer(*(secondary ? scores : work).handle, *staging.handle,
                       vk::BufferCopy(offset * sizeof(Vec4), 0, count * sizeof(Vec4)));
        barrier(Stage::eTransfer, Access::eTransferWrite, Stage::eHost, Access::eHostRead);
    }

    template<class Parameters>
    void run(Kernel kernel, const Parameters& params, uint x, uint y = 1, uint z = 1) {
        static_assert(sizeof(Parameters) == sizeof(Params));
        cmd.bindPipeline(vk::PipelineBindPoint::eCompute, *pipelines[kernel]);
        cmd.pushConstants(*pipelineLayout, vk::ShaderStageFlagBits::eCompute, 0, sizeof(Parameters), &params);
        cmd.dispatch(x, y, z);
        using Access = vk::AccessFlagBits;
        constexpr auto stage = vk::PipelineStageFlagBits::eComputeShader;
        barrier(stage, Access::eShaderWrite, stage, Access::eShaderRead | Access::eShaderWrite);
    }

    void finish() {
        cmd.end();
        device->resetFences(*fence);
        vk::SubmitInfo submission;
        submission.setCommandBuffers(cmd);
        queue.submit(submission, *fence);
        if (device->waitForFences(*fence, true, std::numeric_limits<uint64_t>::max()) != vk::Result::eSuccess)
            throw std::runtime_error("Vulkan inference timed out");
    }
};

} // namespace lgvk
