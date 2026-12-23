import Testing

@testable import LabAvatar

/// a figure in centimeters with z up, facing -y, its arms hanging in an a pose
private let figure: [KawaiiRig.Bone] = {
  func bone(_ name: String,
            _ parent: Int,
            _ x: Double,
            _ y: Double,
            _ z: Double) -> KawaiiRig.Bone
  {
    .init(name: name, parent: parent, rest: .init(translation: SIMD3(x, y, z)))
  }
  // a figure facing -y with z up has its right side at -x
  return [
    bone("Root", -1, 0, 0, 0),
    bone("Hips", 0, 0, 0, 95),
    bone("Spine", 1, 0, 0, 12),
    bone("Chest", 2, 0, 0, 18),
    bone("Neck", 3, 0, 0, 22),
    bone("Head", 4, 0, 0, 10),
    bone("ClavicleL", 3, 4, 0, 16),
    bone("UpperArmL", 6, 14, 0, 0),
    bone("ForearmL", 7, 18, 0, -20),
    bone("HandL", 8, 16, -2, -18),
    bone("ClavicleR", 3, -4, 0, 16),
    bone("UpperArmR", 10, -14, 0, 0),
    bone("ForearmR", 11, -18, 0, -20),
    bone("HandR", 12, -16, -2, -18),
    bone("ThighL", 1, 10, 0, -4),
    bone("CalfL", 14, 0, 0, -42),
    bone("FootL", 15, 0, 0, -42),
    bone("ToeL", 16, 0, -14, -5),
    bone("ThighR", 1, -10, 0, -4),
    bone("CalfR", 18, 0, 0, -42),
    bone("FootR", 19, 0, 0, -42),
    bone("ToeR", 20, 0, -14, -5),
    bone("SwordR", 13, 0, -10, 0),
  ]
}()

private func apart(_ a: SIMD3<Double>,
                   _ b: SIMD3<Double>) -> Double
{
  Turning.length(a - b)
}

/// starts from rest with both feet held where they stand
private func planted(_ rig: AvatarRig) -> [KawaiiRig.Transform]
{
  let rest = rig.globals(rig.bones.map(\.rest))
  rig.begin(rig.bones.map(\.rest))
  for foot in [Humanoid.leftFoot, .rightFoot]
  {
    let i = rig.joints[foot]!
    rig.move(i, to: rest[i].translation, weight: 100)
    rig.turn(i, to: rest[i].rotation, weight: 20)
  }
  return rest
}

@Test func findsTheBody() throws
{
  let rig = try #require(AvatarRig(bones: figure))
  #expect(rig.joints[.leftUpperArm] == 7)
  #expect(rig.joints[.rightToes] == 21)
  #expect(rig.body[22] == nil)
  #expect(apart(rig.up, SIMD3(0, 0, 1)) < 1e-9)
  #expect(apart(rig.forward, SIMD3(0, -1, 0)) < 1e-9)
  #expect(AvatarRig(bones: Array(figure.prefix(10))) == nil)
}

/// a pose nothing pulls on comes back as it was, whatever turns it holds
@Test func restsWhereItBegan() throws
{
  let rig = try #require(AvatarRig(bones: figure))
  var pose = figure.map(\.rest)
  pose[0].rotation = Turning.unit(SIMD4(0, 0, 0.9, 0.3))
  pose[7].rotation = Turning.unit(SIMD4(0.2, -0.3, 0.1, 0.9))
  pose[14].rotation = Turning.unit(SIMD4(0.3, 0.05, 0.02, 0.9))
  pose[4].rotation = Turning.unit(SIMD4(0.1, 0.1, 0.2, 0.9))
  rig.begin(pose)
  let out = try #require(rig.solve())
  let was = rig.globals(pose)
  let now = rig.globals(out)
  for i in figure.indices
  {
    #expect(apart(was[i].translation, now[i].translation) < 0.2)
    #expect(abs((was[i].rotation * now[i].rotation).sum()) > 0.9999)
  }
}

/// a hand pulled out of reach brings the body along and leaves the feet standing
@Test func reachesWithTheWholeBody() throws
{
  let rig = try #require(AvatarRig(bones: figure))
  let rest = planted(rig)
  let hand = rig.joints[.leftHand]!
  let to = SIMD3(35.0, -75, 60)
  rig.move(hand, to: to, weight: 10)
  let out = try #require(rig.solve())
  let now = rig.globals(out)
  #expect(apart(now[hand].translation, to) < 2)
  for foot in [Humanoid.leftFoot, .rightFoot]
  {
    let i = rig.joints[foot]!
    #expect(apart(now[i].translation, rest[i].translation) < 1)
  }
  for i in figure.indices.dropFirst(2)
  {
    #expect(out[i].translation == figure[i].rest.translation)
  }
}

/// hips pulled down from legs that stand dead straight bend both knees forward
@Test func crouches() throws
{
  let rig = try #require(AvatarRig(bones: figure))
  let rest = planted(rig)
  let hips = rig.joints[.hips]!
  rig.move(hips, to: rest[hips].translation - SIMD3(0, 0, 25), weight: 10)
  let now = try rig.globals(#require(rig.solve()))
  #expect(abs(now[hips].translation.z - 70) < 2)
  for (knee, foot) in [(Humanoid.leftLowerLeg, Humanoid.leftFoot), (.rightLowerLeg, .rightFoot)]
  {
    #expect(now[rig.joints[knee]!].translation.y < -10)
    #expect(apart(now[rig.joints[foot]!].translation, rest[rig.joints[foot]!].translation) < 1)
  }
}

/// weight asked for over one foot ends up there
@Test func shiftsItsWeight() throws
{
  let rig = try #require(AvatarRig(bones: figure))
  let rest = planted(rig)
  let foot = rest[rig.joints[.leftFoot]!].translation
  rig.balance(over: foot, weight: 10)
  _ = try #require(rig.solve())
  #expect(abs(rig.centerOfMass.x - foot.x) < 2)
}

/// a head aimed to one side turns its face there
@Test func looks() throws
{
  let rig = try #require(AvatarRig(bones: figure))
  _ = planted(rig)
  let head = rig.joints[.head]!
  let at = SIMD3(200.0, -200, 157)
  rig.aim(head, at: at, weight: 5)
  let now = try rig.globals(#require(rig.solve()))
  let face = Turning.rotate(now[head].rotation, SIMD3(0, -1, 0))
  #expect((face * Turning.unit(at - now[head].translation)).sum() > 0.97)
}

/// solving again and again, as a drag does, settles and stays quick
@Test func dragsSmoothly() throws
{
  let rig = try #require(AvatarRig(bones: figure))
  _ = planted(rig)
  let hand = rig.joints[.rightHand]!
  let start = rig.globals(figure.map(\.rest))[hand].translation
  var last = start
  let clock = ContinuousClock()
  let took = try clock.measure
  {
    for step in 1 ... 60
    {
      rig.clear()
      let rest = rig.globals(figure.map(\.rest))
      for foot in [Humanoid.leftFoot, .rightFoot]
      {
        rig.move(rig.joints[foot]!, to: rest[rig.joints[foot]!].translation, weight: 100)
      }
      let to = start + SIMD3(0, -0.8, 0.8) * Double(step)
      rig.move(hand, to: to, weight: 10)
      let now = try rig.globals(#require(rig.solve()))[hand].translation
      #expect(apart(now, last) < 6)
      last = now
    }
  }
  print("a drag step takes", took / 60)
}
