# SwiftLabAvatar

[LabAvatar](https://github.com/meshula/LabAvatar) as a Swift package: full body posing and swinging bone chains for a
character's skeleton.

- `AvatarRig` poses a whole body at once. Pull a hand, plant the feet, keep the balance, aim the head, and every joint
  finds its place inside anatomical limits.
- `KawaiiRig` swings hair, tails, robes and capes behind an animation. It replaces SwiftLabKawaiiPhysics, with the same
  API.

```swift
.package(url: "https://github.com/wabiverse/SwiftLabAvatar.git", from: "0.1.0")
```

LabAvatar is a git submodule, so clone with `--recurse-submodules` to build this package on its own.

## License

MIT, like LabAvatar itself. Its Momentum and KawaiiPhysics parts carry their own MIT licenses, and its LabRCSF joint
mapping data is CC BY-SA 4.0. See `LICENSE` and `LabAvatar/THIRD_PARTY/LabRCSF.md`.
