import Testing

@testable import LabAvatar

/// a three bone chain sticking out sideways from a root droops under gravity and stays finite
@Test func chainHangs()
{
  let out = KawaiiRig.Transform(translation: SIMD3(0.2, 0, 0))
  let rig = KawaiiRig(bones: [
    .init(name: "root", parent: -1, rest: .init(translation: SIMD3(0, 1, 0))),
    .init(name: "mid", parent: 0, rest: out),
    .init(name: "tip", parent: 1, rest: out),
  ])
  #expect(rig.addChain(root: "root", .init(damping: 0.1, stiffness: 0, radius: 0.02)) != nil)
  #expect(rig.initialize() == 1)

  var pose = rig.bones.map(\.rest)
  for _ in 0 ..< 120
  {
    pose = rig.step(1.0 / 60, pose: rig.bones.map(\.rest))
  }

  var place = SIMD3<Double>(0, 1, 0)
  var turn = pose[0].rotation
  for t in pose.dropFirst()
  {
    place += rotate(turn, t.translation)
    turn = multiply(turn, t.rotation)
  }
  #expect(place.x.isFinite && place.y.isFinite)
  #expect(place.y < 0.9)
}

/// two strands sticking out side by side in one chain, held together at their tips, droop and stay the rest gap apart
@Test func strandsStayJoined()
{
  let out = KawaiiRig.Transform(translation: SIMD3(0.2, 0, 0))
  let rig = KawaiiRig(bones: [
    .init(name: "root", parent: -1, rest: .init(translation: SIMD3(0, 1, 0))),
    .init(name: "a0", parent: 0, rest: .init(translation: SIMD3(0, 0, 0.1))),
    .init(name: "a1", parent: 1, rest: out),
    .init(name: "b0", parent: 0, rest: .init(translation: SIMD3(0, 0, -0.1))),
    .init(name: "b1", parent: 3, rest: out),
  ])
  guard let chain = rig.addChain(root: "a0", .init(damping: 0.1, stiffness: 0, radius: 0.02)) else
  {
    Issue.record("no chain")
    return
  }

  rig.addRoot(chain: chain, root: "b0")
  rig.addConstraint(chain: chain, "a1", "b1")
  #expect(rig.initialize() == 1)

  var pose = rig.bones.map(\.rest)
  for _ in 0 ..< 120
  {
    pose = rig.step(1.0 / 60, pose: rig.bones.map(\.rest))
  }

  /// where a bone ends up, walked down from the root
  func place(_ path: [Int]) -> SIMD3<Double>
  {
    var at = pose[0].translation
    var turn = pose[0].rotation
    for i in path
    {
      at += rotate(turn, pose[i].translation)
      turn = multiply(turn, pose[i].rotation)
    }
    return at
  }

  let a = place([1, 2])
  let b = place([3, 4])
  #expect(a.y < 0.95 && b.y < 0.95)
  #expect(abs(distance(a - b) - 0.2) < 0.03)
}

private func distance(_ v: SIMD3<Double>) -> Double
{
  (v * v).sum().squareRoot()
}

private func multiply(_ a: SIMD4<Double>,
                      _ b: SIMD4<Double>) -> SIMD4<Double>
{
  SIMD4(a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z)
}

private func rotate(_ q: SIMD4<Double>,
                    _ v: SIMD3<Double>) -> SIMD3<Double>
{
  let p = multiply(multiply(q, SIMD4(v.x, v.y, v.z, 0)), SIMD4(-q.x, -q.y, -q.z, q.w))
  return SIMD3(p.x, p.y, p.z)
}
