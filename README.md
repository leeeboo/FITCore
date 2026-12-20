# FITCore

FITCore 是一个采用 [MITNC-1.0 许可](https://github.com/the-shop/mitnc/blob/main/LICENSE) 的 C++17 库，负责 FIT 解码、标准化、暂停处理、距离与配速修正和按时间采样。
CMake 和 SwiftPM 编译同一份实现。库可单独检出，不需要插件 SDK 或其他产品仓库。

## 构建和测试

在仓库根目录使用 CMake 3.24 或更新版本。Windows 使用 Visual Studio 2022，
在配置命令末尾添加 `-A x64`。

```sh
cmake -S . -B build -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

CMake 消费方用 `add_subdirectory(core)` 引入本仓库，链接 `FITCore::FITCore`。
若只需解析器，设置 `FITCORE_BUILD_SESSION=OFF` 并链接 `rto_fit_parser`。

在 macOS 上通过 SwiftPM 5.9 或更新版本验证 C 模块和采样边界。

```sh
swift build
swift test
```

当本仓库检出到 `core/` 时，在父包依赖中加入 `.package(path: "core")`，
目标依赖使用 `.product(name: "CRTOCore", package: "core")`。

## 调用

[会话和 V1–V6 快照](include/RTOCoreBridge.h) 与
[值序列和解析选项](include/RTOTelemetryCore.h) 都是 C 接口。
创建一次会话，按活动时间采样。合法的 0 与缺失值通过 `valid_fields` 区分。

```swift
import CRTOCore

func sample(path: String, at seconds: Double) -> RTOTelemetrySnapshotV6? {
    var error = RTOCoreErrorV1()
    guard let session = path.withCString({ rto_session_create_v1($0, &error) }) else {
        return nil
    }
    defer { rto_session_release_v1(session) }
    var value = RTOTelemetrySnapshotV6()
    guard rto_session_sample_v6(session, seconds, &value, &error) else { return nil }
    return value
}
```

示例演示一次读取。播放和拖动时应在文件载入后持有会话，逐帧只调用采样函数。
会话不可变，可并发、倒序和重复查询。共享给其他持有者时配对调用
`rto_session_retain_v1` 和 `rto_session_release_v1`。天气文本按字节数复制，
不能在会话释放后继续使用借用的指针。

## 来源和授权

本仓库的代码、测试和构建文件按 [MITNC-1.0 许可](https://github.com/the-shop/mitnc/blob/main/LICENSE) 开源，可商用、修改和再分发，请保留版权及许可声明。
[NOTICE](NOTICE) 记录了代码来源和历史授权。原产品的插件、应用、界面和品牌不在本次授权范围内。

提交测试时请用合成数据，不要上传真实运动文件、轨迹、设备标识或个人信息。
