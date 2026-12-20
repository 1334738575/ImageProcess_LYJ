# ALIKED、SuperPoint、LightGlue 和 XFeat Vulkan 推理

C++17 库的提取器接收 uint8 RGB 或灰度图，输出像素坐标、关键点分数和描述子。每张图最多支持 8192 个关键点。各模型独立加载所需的着色器和权重，使用 Vulkan 1.0 计算管线和 FP32。

## 在 SLAM_LYJ 中从源码构建

从 SLAM_LYJ 根目录运行 `cmake --preset models`、`cmake --build --preset models` 和 `ctest --preset models` 可单独构建并测试四个动态库。`models-android` 和 `models-ios` 供移动端交叉编译。`full` 和 `prebuilt` 都直接编译当前目录下的模型实现和着色器。

## 向外部桌面 C++ 工程发布编译结果

将需要的 ZIP 解压到同一个父目录，例如 `D:/models`。保留各包的顶层文件夹。Windows x64 Release 包自带 DLL、导入库、头文件、权重、SPIR-V、CMake 配置和示例。消费端只需 CMake、C++ 编译器，运行时使用 Vulkan 驱动和 MSVC x64 运行库。

| 包名 | 头文件 | 接口与输入 |
| --- | --- | --- |
| SuperPointVulkan | [lgvk/superpoint.h](lgvk/superpoint.h) | `lgvk_extract` 提取 256 维描述子，`resize=0` 使用原分辨率 |
| LightGlueVulkan | [lgvk/lightglue.h](lgvk/lightglue.h) | `lgvk_match` 接收两组 SuperPoint 特征及各自的宽高 |
| XFeatVulkan | [lgvk/xfeat.h](lgvk/xfeat.h) | `lgvk_xfeat_extract` 提取 64 维描述子，`lgvk_xfeat_match` 直接匹配，`lgvk_mnn64_*` 按帧缓存匹配 |
| AlikedVulkan | [lgvk/aliked.h](lgvk/aliked.h) | `lgvk_aliked_extract` 提取 T16 或 N16，`lgvk_aliked_set` 上传描述子，`lgvk_aliked_match` 执行全局双向最近邻 |

在创建应用目标的 CMakeLists.txt 中调用对应的部署函数。例子使用两个独立包完成 SuperPoint 提取与 LightGlue 匹配。

```cmake
cmake_minimum_required(VERSION 3.20)
project(feature_app LANGUAGES CXX)
find_package(SuperPointVulkan 1 CONFIG REQUIRED)
find_package(LightGlueVulkan 1 CONFIG REQUIRED)
add_executable(feature_app main.cpp)
target_compile_features(feature_app PRIVATE cxx_std_17)
target_link_libraries(feature_app PRIVATE
    SuperPointVulkan::SuperPointVulkan LightGlueVulkan::LightGlueVulkan)
SuperPointVulkan_deploy(feature_app)
LightGlueVulkan_deploy(feature_app)
```

```powershell
cmake -S . -B build -A x64 -DCMAKE_PREFIX_PATH=D:/models
cmake --build build --config Release
```

部署函数在链接后复制 DLL 及其同名资源文件夹。分发应用时一起复制这两项。创建上下文时目录参数传 `nullptr`，库会从自身所在目录定位权重和着色器。也可以传 UTF-8 资源路径，CMake 中的 `<包名>_MODEL_DIR` 指向安装时的资源目录。每个线程各自创建上下文，跨帧复用。图像使用程序已有的像素缓冲区，行跨度以字节为单位，`LgvkImage` 字段顺序为 `{pixels, width, height, channels, row_bytes}`。

各包的 `share/<包名>/example` 都可以独立构建。参考 [XFeat](examples/xfeat.cpp)、[ALIKED](examples/aliked.cpp)、[SuperPoint](examples/superpoint.cpp) 和 [LightGlue](examples/lightglue.cpp)。ALIKED 提取器和匹配器创建时传相同的维度，64 对应 T16，128 对应 N16。基于相机标定和先验位姿的球面引导由主工程 `AlikedFeatureMatcher` 处理。各模型源许可位于包内的 `share/<包名>/LICENSE.txt`。

## 从源码生成独立包

在 SLAM_LYJ 仓库根目录使用 Vulkan SDK 和 C++17 编译器构建。`models` 已包含四个模型所需的推理权重。可通过 `-DLGVK_MODEL_DIR=...` 优先读取自定义权重。

```powershell
cmake -S ImageProcess_LYJ/thirdParty/lightglue_vulkan -B build-vulkan-models -A x64 -DLGVK_BUILD_PACKAGES=ON
cmake --build build-vulkan-models --config Release --target vulkan_packages --parallel 3
```

输出目录为 `build-vulkan-models/packages/Release`。单独生成一个包可将构建目标替换为 `package_XFeatVulkan` 等。也可在构建后使用 `cmake --install build-vulkan-models --config Release --component XFeatVulkan --prefix D:/models/XFeatVulkan` 直接安装到指定目录。

## 工程内使用 ALIKED

主工程配置 `-DSLAM_LYJ_WITH_VULKAN_ALIKED=ON` 后构建 `sparse_reconstruction`。图像模块链接从源码生成的 `AlikedVulkan`。关闭 `LGVK_BUILD_PACKAGES` 可仅构建这个模型。引导匹配使用程序旁的 `aliked` 资源目录。T16 和 N16 推理权重随源码提供，来自 Shiaoming/ALIKED 的对应检查点，可用 `pack_weights.py --aliked --checkpoint 模型.pth --output 模型.avk` 重新打包。

```cpp
SLAM_LYJ_Tex::ProcessorTex::Options options;
options.feature_type = SLAM_LYJ_Tex::FeatureType::AlikedT16;
options.pre_tcws = prior_tcws;
options.output_directory = output_dir;
SLAM_LYJ_Tex::ProcessorTex processor(nullptr, options);
bool ok = processor.processCompressedImages(images, cameras);
```

`AlikedFeatureMatcher` 接收程序中的压缩图和对应标定。T16 生成 64 维描述子，`AlikedN16` 生成 128 维描述子。推理按输入尺寸补边到 32 的倍数，大图按显卡缓冲区上限分块，块边保留 128 像素邻域。网络的多尺度插值和可变形采样受分块范围影响，结果可能与整图一次推理略有差异。输出坐标以输入图像素为单位，每帧默认最多 4096 点。

命令行用 `--feature aliked-t16` 或 `--feature aliked-n16`，用 `--aliked-max-points` 指定每帧点数上限。匹配按帧缓存描述子，余弦阈值默认 0.82。先验通过抽样检验后启用球面极线引导，几何验证失败时重试全局双向最近邻。可用 `--aliked-global` 直接执行全局匹配。

## 构建和准备权重

从仓库根目录执行。编译需要 CMake、C++17 编译器、含 Vulkan-Hpp 和 glslc 的 Vulkan SDK。离线转换权重时使用装有 PyTorch 和 NumPy 的 Python。

```powershell
cmake -S ImageProcess_LYJ/thirdParty/lightglue_vulkan -B build-lightglue
cmake --build build-lightglue --config Release --parallel 4
Copy-Item ImageProcess_LYJ/thirdParty/lightglue_vulkan/models/* -Destination build-lightglue/bin
```

按需执行权重转换命令。用 `--checkpoint` 指定同结构的权重。SuperPoint 和 LightGlue 默认读取 `SP_LG/weights` 下的 `superpoint_v1.pth` 和 `superpoint_lightglue.pth`。打包时重排卷积和 Q/K/V 权重，将注意力输出投影合并到前馈层，保留 9 个匹配头。部署全部模型时复制 `build-lightglue/bin` 下的动态库、SPIR-V 文件、打包权重和对应许可。运行时需要 Vulkan 驱动和平台 C++ 运行库。

## C++ 按帧缓存和匹配

综合库接口见 [lightglue.h](lightglue.h)，可运行的 C++17 示例见 [match_frames.cpp](match_frames.cpp)。示例用 OpenCV 读取图片，用 Vulkan XFeat 提取一次特征并将描述子上传到独立的匹配器。图像 ID 按命令行顺序从 0 开始。下面的命令在仓库根目录执行，`$dataset` 指向含编号图片的目录，先按上面的命令准备 `xfeat.xfvk`。

```powershell
cmake -S ImageProcess_LYJ/thirdParty/lightglue_vulkan -B build-lightglue -DLGVK_BUILD_EXAMPLE=ON "-DOpenCV_DIR=$PWD/external/opencv-msvc/opencv/build/x64/vc16/lib"
cmake --build build-lightglue --config Release --target match_frames --parallel 4
& .\build-lightglue\bin\match_frames.exe .\build-lightglue\bin "$dataset\0.jpg" "$dataset\1.jpg" "$dataset\4.jpg"
```

在现有 CMake 工程中可以直接链接目标，`my_app` 替换为应用的目标名。

```cmake
add_subdirectory(ImageProcess_LYJ/thirdParty/lightglue_vulkan)
target_link_libraries(my_app PRIVATE lightglue_vk)
```

使用已编译的 Windows x64 Release 库时，添加包含目录 `ImageProcess_LYJ/thirdParty/lightglue_vulkan`，链接 `build-lightglue/Release/lightglue_vk.lib`，将 `build-lightglue/bin/lightglue_vk.dll` 放到应用程序旁。单独做 64 维匹配只需再将 `xmatch.spv`、`xbest.spv` 放入传给 `lgvk_create_mnn64` 的 UTF-8 目录。OpenCV 只用于示例中的图像解码与颜色转换。

1. 每个工作线程创建一个 `lgvk_create_mnn64` 上下文。每帧调用一次 `lgvk_mnn64_set`，传入帧号、连续的行优先 float32 描述子和行数，每行 64 维且已单独做 L2 归一化。支持同一模型生成的 XFeat 或 ALIKED-T16 描述子。上传成功后可释放 CPU 描述子，关键点坐标留在 CPU，顺序与描述子行一致。每帧 4096 个描述子占 1 MiB 数据。
2. 遍历候选图像对，用 `lgvk_mnn64_match` 传入两个帧号和余弦阈值。输出数组至少容纳两帧点数的较小值。返回负数时在当前线程读取 `lgvk_error()`。零表示匹配为空。缓存中存在的空帧可以参与匹配。
3. 对于每个 `LgvkMatch`，`first` 和 `second` 分别是两张图的描述子行号，`score` 为余弦相似度。转成 OpenCV 匹配时可使用 `cv::DMatch(int(m.first), int(m.second), 1.0f - m.score)`。取出两帧对应的原图像素坐标，交给鱼眼几何验证。原图坐标应保留浮点精度。
4. 同一帧号再次调用 `lgvk_mnn64_set` 会替换旧数据。最后使用某帧后调用 `lgvk_mnn64_remove` 回收显存，最后调用 `lgvk_destroy_mnn64` 释放整个缓存。若只匹配一次，已有 XFeat 上下文可直接调用 `lgvk_xfeat_match`。

## XFeat 稀疏提取和匹配

XFeat 默认转换 `XFEAT/weights/xfeat.pt`，把推理时的 BatchNorm 合并到各层卷积。单独部署 XFeat 只需动态库、9 个 `x*.spv` 和 `xfeat.xfvk`。脚本依赖 NumPy 和 Pillow。将 `$dataset` 设为含编号图像和 `cam_0.txt` 的目录，`$pairs` 指向 PairTextVersion 1 配对文件，`$output` 设为输出目录。

```powershell
python ImageProcess_LYJ/scripts/xfeat_feature_match.py --dataset $dataset --pairs $pairs --output-dir $output --device vulkan
python tests/compare_xfeat_vulkan.py "$dataset/0.jpg" "$dataset/4.jpg" --threads 10 --repeats 3
```

脚本生成 `features.txt` 和 `rawmatches.txt`。默认参数为 `--max-keypoints 4096 --detection-threshold 0.05 --min-cossim 0.82`。用 `--vulkan-dir` 指定部署目录，`--weights` 可指定其他已打包的 `.xfvk` 文件。对比脚本需要原版 PyTorch 环境，从解码后的 RGB 图像开始计时，分别预热一次，按原图坐标比较关键点和匹配端点。浮点误差可能改变接近同分的关键点顺序。

将 `ImageProcess_LYJ/thirdParty` 加入 Python 模块搜索路径后，可以复用同一上下文。

```python
from lightglue_vulkan import VulkanXFeat

model = VulkanXFeat(max_keypoints=4096, detection_threshold=0.05)
first = model.extract(rgb0)
second = model.extract(rgb1)
i, j = model.match(first["descriptors"], second["descriptors"], min_cossim=0.82)
xy0, xy1 = first["keypoints"][i], second["keypoints"][j]
```

接口对应原版的 `detectAndCompute` 和 `match`。图像每边至少为 32 像素，面积上限为 32 × 1024 × 1024 像素，受设备存储缓冲区上限约束。CPU 将尺寸向下对齐到 32 的倍数，完成双线性缩放、RGB 均值和全图实例归一化。Vulkan 分块计算首个卷积块，在整图上融合多尺度特征并执行 5×5 非极大值抑制。CPU 选择得分最高的点，GPU 进行双三次采样和归一化。输出为 `keypoints [N,2]`、`scores [N]`、`descriptors [N,64]`。匹配器按 32×32 分块同时求两个方向的最近邻，按第一张图的索引顺序返回互相匹配的点。阈值大于零时要求余弦相似度严格大于阈值。

原生接口见 [lightglue.h](lightglue.h)。每个线程用 `lgvk_create_xfeat` 创建上下文，路径使用 UTF-8，权重路径传入空指针时选择部署目录内的 `xfeat.xfvk`。调用 `lgvk_xfeat_extract` 和 `lgvk_xfeat_match`，完成后用 `lgvk_destroy_xfeat` 释放。

## SuperPoint 和 LightGlue 匹配流程

在 `ImageProcess_LYJ/scripts/lightglue_feature_match.py` 的原命令上加 `--device vulkan` 即可同时启用两个 Vulkan 模型。Python 端只需要 NumPy 和 OpenCV。单独加 `--matcher vulkan` 可以使用 PyTorch 提取特征，再交给 Vulkan 匹配。脚本默认走 PyTorch 路径。用 `--vulkan-dir` 指定部署目录。

```powershell
python ImageProcess_LYJ/scripts/lightglue_feature_match.py --dataset $dataset --pairs $pairs --output-dir $output --device vulkan --max-keypoints 1024
```

`$dataset` 包含从 0 开始编号的图像和 `cam_0.txt`，`$pairs` 指向 PairTextVersion 1 配对文件，`$output` 是输出目录。默认阈值为 0.1，最大层数为 9。可用 `--vulkan-layers 4` 限制计算量，截断会改变部分匹配。各层使用对应的匹配头。

### 独立推理

原生接口见 [lightglue.h](lightglue.h)。每个线程通过 `lgvk_create_extractor` 和 `lgvk_create` 创建可重复使用的上下文，传入 UTF-8 编码的部署目录。对每张图调用一次 `lgvk_extract`，再对各图像对调用 `lgvk_match`。为匹配结果分配 `min(count0, count1)` 个 `LgvkMatch`。默认参数为 `LgvkOptions{9, 0.1f, 0.95f, 0.99f}`。完成后分别用 `lgvk_destroy_extractor` 和 `lgvk_destroy` 释放。

默认将长边缩放至 1024 像素，`resize=0` 保留原尺寸。缩放后的两边至少为 8 像素，总面积上限为 32 × 1024 × 1024 像素，同时受显卡存储缓冲区上限约束。CPU 完成灰度转换、高斯抗锯齿缩放和 Top-K 选择，Vulkan 执行卷积、池化、非极大值抑制、描述子采样与归一化。大图采用重叠分块，关键点抑制在拼接后的完整分数图上执行。

Python 接口只需 NumPy 和上述运行文件。将 `ImageProcess_LYJ/thirdParty` 加入模块搜索路径后调用。

```python
from lightglue_vulkan import VulkanLightGlue, VulkanSuperPoint

extractor = VulkanSuperPoint(max_keypoints=1024)
matcher = VulkanLightGlue()
first = extractor.extract(rgb0, resize=1024)
second = extractor.extract(rgb1, resize=1024)
pairs, scores, layers = matcher.match(first, second)
```

关键点和描述子分别为形状 `[N, 2]` 与 `[N, 256]` 的 float32 数组，也接受前导批次维 1。传入 `depth_confidence=-1, width_confidence=-1` 可固定运行全部指定层并关闭裁剪。

### 对比

```powershell
python tests/compare_lightglue_vulkan.py SP_LG/assets/DSC_0410.JPG SP_LG/assets/DSC_0411.JPG --max-keypoints 1024 --full-pipeline
```

`--full-pipeline` 分别计时两个后端的提取和匹配总耗时，按原图坐标比较关键点、描述子及最终匹配。计时从内存中的图像开始，排除文件解码和模型初始化。省略该参数可复用同一份 PyTorch 特征，只对比匹配器。脚本分别预热一次，默认报告随后三次运行的中位耗时。
