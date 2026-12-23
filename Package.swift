// swift-tools-version: 6.1
import PackageDescription

let package = Package(
  name: "SwiftLabAvatar",
  platforms: [
    .macOS(.v15),
    .visionOS(.v1),
    .iOS(.v18),
    .tvOS(.v18),
  ],
  products: [
    .library(
      name: "LabAvatar",
      type: .dynamic,
      targets: [
        "LabAvatar",
      ]
    ),
  ],
  targets: [
    // LabAvatar, its Momentum solver and its Kawaii physics, behind headers that swift can read
    .target(
      name: "LabAvatarHost",
      path: ".",
      exclude: [
        "LabAvatar/src/LabAvatar/RcsfMappingData.inc",
      ],
      sources: [
        "LabAvatar/MomentumLib/src",
        "LabAvatar/KawaiiPhysicsLib/src",
        "LabAvatar/src",
        "Sources/LabAvatarHost",
      ],
      publicHeadersPath: "include",
      cxxSettings: [
        .headerSearchPath("LabAvatar/MomentumLib/include"),
        .headerSearchPath("LabAvatar/KawaiiPhysicsLib/include"),
        .headerSearchPath("LabAvatar/include"),
      ],
      linkerSettings: [
        .linkedLibrary("pthread", .when(platforms: [.linux])),
      ]
    ),

    .target(
      name: "LabAvatar",
      dependencies: [
        .target(name: "LabAvatarHost"),
      ],
      path: "Sources/LabAvatar",
      swiftSettings: [
        .interoperabilityMode(.Cxx),
      ]
    ),

    .testTarget(
      name: "LabAvatarTests",
      dependencies: [
        .target(name: "LabAvatar"),
      ],
      swiftSettings: [
        .interoperabilityMode(.Cxx),
      ]
    ),
  ],
  cxxLanguageStandard: .cxx20
)
