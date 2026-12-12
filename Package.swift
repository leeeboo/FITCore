// swift-tools-version: 5.9
import PackageDescription

let package = Package(
    name: "FITCore",
    platforms: [.macOS(.v12)],
    products: [.library(name: "CRTOCore", targets: ["CRTOCore"])],
    targets: [
        .target(
            name: "CRTOCore",
            path: ".",
            exclude: ["tests"],
            sources: ["RTOCoreBridge.cpp", "fit"],
            publicHeadersPath: "include"
        ),
        .testTarget(name: "FITCoreTests", dependencies: ["CRTOCore"], path: "tests/Swift")
    ],
    cxxLanguageStandard: .cxx17
)
