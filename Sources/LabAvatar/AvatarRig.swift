import CxxStdlib
import LabAvatarHost

/// a character's whole body, posed by saying where some of it should be and letting the rest follow
///
/// Any skeleton will do, in any units and facing any way, as long as its body joints are known. Places and turns go in
/// and come out in the space of the skeleton's roots. Joints that are no part of the body ride along with their parents.
public final class AvatarRig
{
  public typealias Bone = KawaiiRig.Bone
  public typealias Transform = KawaiiRig.Transform

  /// how a pose is found
  public struct Settings: Equatable, Sendable
  {
    /// whether the joints stay inside what a body can do
    public var limits: Bool
    /// how hard the body holds the pose it began with, where 1 is natural and more is stiffer
    public var stiffness: Double

    public init(limits: Bool = true,
                stiffness: Double = 1)
    {
      self.limits = limits
      self.stiffness = stiffness
    }
  }

  public let bones: [Bone]
  /// which joint of the body each bone is, for those that are one
  public let body: [Int: Humanoid]
  public let joints: [Humanoid: Int]

  private let host: AvatarHost.HostAvatar
  /// the bones the solver knows, parents before children, and each one's place in that list
  private let solved: [Int]
  private let index: [Int: Int]
  /// the solver's parent of each bone it knows, as a bone, or -1
  private let above: [Int]
  /// the turn from the skeleton's space to the solver's, and the solver's meters in one of the skeleton's units
  private let frame: SIMD4<Double>
  private let scale: Double
  /// the turn each solved bone has in the solver's space when the solver calls it unturned
  private let calm: [SIMD4<Double>]

  private var locals: [Transform]

  /// makes a rig from a skeleton at rest, or returns nil when its joints make no body. The bones' own names tell which
  /// joints they are when no body is given.
  public init?(bones: [Bone],
               body: [Int: Humanoid]? = nil)
  {
    let body = body ?? Humanoid.named(bones.map(\.name), parents: bones.map(\.parent))
    let joints = Dictionary(body.map { ($1, $0) }, uniquingKeysWith: min)
    guard bones.indices.allSatisfy({ bones[$0].parent < $0 }),
          Humanoid.needed.allSatisfy({ joints[$0] != nil }) else { return nil }

    self.bones = bones
    self.body = body
    self.joints = joints
    locals = bones.map(\.rest)

    let rest = Self.globals(bones, locals)
    func place(_ joint: Humanoid) -> SIMD3<Double> { rest[joints[joint]!].translation }

    // the body's own up and sides, squared to the nearest axis so that a slouching rest pose still stands upright
    let up = Self.axis(place(.head) - place(.hips))
    var right = place(.rightUpperLeg) - place(.leftUpperLeg)
    right -= up * (up * right).sum()
    guard Turning.length(right) > 1e-9 else { return nil }

    let square = Self.axis(right)
    right = (square * Turning.unit(right)).sum() > 0.9 ? square : Turning.unit(right)
    let back = Turning.cross(right, up)
    let frame = Turning.inverse(Turning.axes(right, up, back))

    // legs this long make a body the size the solver's weights are made for, whatever units the skeleton is in
    let leg = Turning.length(place(.leftLowerLeg) - place(.leftUpperLeg))
      + Turning.length(place(.leftFoot) - place(.leftLowerLeg))
    guard leg > 1e-9 else { return nil }

    let scale = 0.85 / leg

    // the limits are measured from a t pose, so each limb's rest is turned until it lies in one
    var straighten: [Int: SIMD4<Double>] = [:]
    func lay(_ top: Humanoid,
             _ mid: Humanoid,
             _ end: Humanoid,
             along: SIMD3<Double>,
             tip: Bool)
    {
      let upper = Turning.rotate(frame, place(mid) - place(top))
      let lower = Turning.rotate(frame, place(end) - place(mid))
      let first = Turning.aim(upper, along)
      let second = Turning.multiply(Turning.aim(Turning.rotate(first, lower), along), first)
      straighten[joints[top]!] = first
      straighten[joints[mid]!] = second
      if tip { straighten[joints[end]!] = second }
    }
    lay(.leftUpperArm, .leftLowerArm, .leftHand, along: SIMD3(-1, 0, 0), tip: true)
    lay(.rightUpperArm, .rightLowerArm, .rightHand, along: SIMD3(1, 0, 0), tip: true)
    lay(.leftUpperLeg, .leftLowerLeg, .leftFoot, along: SIMD3(0, -1, 0), tip: false)
    lay(.rightUpperLeg, .rightLowerLeg, .rightFoot, along: SIMD3(0, -1, 0), tip: false)

    let solved = bones.indices.filter { body[$0] != nil && joints[body[$0]!] == $0 }
    var index: [Int: Int] = [:]
    for (k, i) in solved.enumerated()
    {
      index[i] = k
    }

    var above: [Int] = []
    var calm: [SIMD4<Double>] = []
    var names = AvatarHost.HostNames()
    var humanoids = AvatarHost.HostNames()
    var parents = AvatarHost.HostParents()
    var offsets = AvatarHost.HostNumbers()
    for i in solved
    {
      var p = bones[i].parent
      while p >= 0, index[p] == nil
      {
        p = bones[p].parent
      }
      above.append(p)

      let lie = straighten[i] ?? SIMD4(0, 0, 0, 1)
      calm.append(Turning.multiply(lie, Turning.multiply(frame, rest[i].rotation)))

      var offset = Turning.rotate(frame, rest[i].translation - (p < 0 ? SIMD3.zero : rest[p].translation)) * scale
      if p >= 0, let lie = straighten[p] { offset = Turning.rotate(lie, offset) }
      names.push_back(std.string(bones[i].name))
      humanoids.push_back(std.string(body[i]!.rawValue))
      parents.push_back(Int32(p < 0 ? -1 : index[p]!))
      offsets.push_back(offset.x)
      offsets.push_back(offset.y)
      offsets.push_back(offset.z)
    }

    guard let host = AvatarHost.HostAvatar.create(names, humanoids, parents, offsets) else { return nil }

    self.host = host
    self.solved = solved
    self.index = index
    self.above = above
    self.frame = frame
    self.scale = scale
    self.calm = calm
    begin(locals)
  }

  deinit
  {
    AvatarHost.HostAvatar.destroy(host)
  }

  /// the way the character faces at rest, and the way its head points
  public var forward: SIMD3<Double>
  {
    Turning.rotate(Turning.inverse(frame), SIMD3(0, 0, -1))
  }

  public var up: SIMD3<Double>
  {
    Turning.rotate(Turning.inverse(frame), SIMD3(0, 1, 0))
  }

  /// starts from a pose, given as each bone in its parent's space. Every solve until the next `begin` leaves from here.
  public func begin(_ pose: [Transform])
  {
    precondition(pose.count == bones.count, "a pose has a transform for every bone")

    locals = pose
    let placed = Self.globals(bones, pose)
    let turned = solved.indices.map { turn(placed[solved[$0]].rotation, $0) }
    var flat: [Double] = []
    flat.reserveCapacity(solved.count * 7)
    for (k, i) in solved.enumerated()
    {
      let p = above[k]
      var place = placed[i].translation
      var rotation = turned[k]
      if p >= 0
      {
        let undo = Turning.inverse(turned[index[p]!])
        place = Turning.rotate(undo, Turning.rotate(frame, place - placed[p].translation)) * scale
        rotation = Turning.multiply(undo, rotation)
      }
      else
      {
        place = Turning.rotate(frame, place) * scale
      }
      flat += [
        place.x,
        place.y,
        place.z,
        rotation.x,
        rotation.y,
        rotation.z,
        rotation.w,
      ]
    }
    host.clearTargets()
    host.start(flat)
  }

  /// forgets every target, keeping the pose begun with
  public func clear()
  {
    host.clearTargets()
  }

  /// pulls a bone to a place. A weight of 1 is a firm pull, and a pin that must not slip wants far more.
  public func move(_ bone: Int,
                   to place: SIMD3<Double>,
                   weight: Double = 1)
  {
    guard let k = index[bone] else { return }

    let to = Turning.rotate(frame, place) * scale
    host.addPosition(Int32(k), to.x, to.y, to.z, weight * 100)
  }

  /// turns a bone to an orientation
  public func turn(_ bone: Int,
                   to rotation: SIMD4<Double>,
                   weight: Double = 1)
  {
    guard let k = index[bone] else { return }

    let to = turn(rotation, k)
    host.addOrientation(Int32(k), to.x, to.y, to.z, to.w, weight * 2)
  }

  /// points the front of a bone, such as the head's face, at a place
  public func aim(_ bone: Int,
                  at place: SIMD3<Double>,
                  weight: Double = 1)
  {
    guard let k = index[bone] else { return }

    let to = Turning.rotate(frame, place) * scale
    host.addAim(Int32(k), 0, 0, -1, to.x, to.y, to.z, weight * 2)
  }

  /// keeps the body's weight over a place on the ground
  public func balance(over place: SIMD3<Double>,
                      weight: Double = 1)
  {
    let to = Turning.rotate(frame, place) * scale
    host.setBalance(to.x, to.z, weight * 100)
  }

  /// finds the pose that meets the targets, as each bone in its parent's space, or returns nil when there is none
  public func solve(_ settings: Settings = Settings()) -> [Transform]?
  {
    let stiffness = max(settings.stiffness, 0.01)
    for (k, i) in solved.enumerated()
    {
      // the trunk leads a reach less than the limb does, and the hips move more willingly than they turn
      let turn = switch body[i]!
      {
        case .hips: 0.4
        case .spine, .chest, .upperChest: 0.15
        case .leftShoulder, .rightShoulder: 0.2
        case .neck, .head: 0.1
        case .leftHand, .rightHand, .leftFoot, .rightFoot, .leftToes, .rightToes: 0.05
        default: 0.02
      }
      host.setStiffness(Int32(k), turn * stiffness, 0.5 * stiffness)
    }

    var flat = [Double](repeating: 0, count: solved.count * 7)
    guard host.solve(settings.limits, &flat) >= 0 else { return nil }

    let undo = Turning.inverse(frame)
    var globals: [Transform] = []
    globals.reserveCapacity(bones.count)
    var out = locals
    for i in bones.indices
    {
      let p = bones[i].parent
      let parent = p < 0 ? Transform.identity : globals[p]
      guard let k = index[i]
      else
      {
        globals.append(Self.join(parent, locals[i]))
        continue
      }

      let at = SIMD3(flat[k * 7],
                     flat[k * 7 + 1],
                     flat[k * 7 + 2])
      let turned = SIMD4(flat[k * 7 + 3],
                         flat[k * 7 + 4],
                         flat[k * 7 + 5],
                         flat[k * 7 + 6])
      let global = Transform(translation: Turning.rotate(undo, at) / scale,
                             rotation: Turning.multiply(undo, Turning.multiply(turned, calm[k])))
      let back = Turning.inverse(parent.rotation)
      let local = Transform(translation: Turning.rotate(back, global.translation - parent.translation),
                            rotation: Turning.unit(Turning.multiply(back, global.rotation)))
      // only the hips are carried through space, and every other bone keeps the length it began with
      out[i] = Transform(translation: body[i] == .hips ? local.translation : locals[i].translation,
                         rotation: local.rotation)
      globals.append(Self.join(parent, out[i]))
    }
    return out
  }

  /// where the weight of the last pose solved sits
  public var centerOfMass: SIMD3<Double>
  {
    var at = [Double](repeating: 0, count: 3)
    host.centerOfMass(&at)
    return Turning.rotate(Turning.inverse(frame), SIMD3(at[0], at[1], at[2])) / scale
  }

  /// every bone of a pose in the skeleton's space
  public func globals(_ pose: [Transform]) -> [Transform]
  {
    Self.globals(bones, pose)
  }

  /// the solver's turn for a solved bone turned some way in the skeleton's space
  private func turn(_ rotation: SIMD4<Double>,
                    _ k: Int) -> SIMD4<Double>
  {
    Turning.unit(Turning.multiply(Turning.multiply(frame, rotation), Turning.inverse(calm[k])))
  }

  private static func globals(_ bones: [Bone],
                              _ pose: [Transform]) -> [Transform]
  {
    var out: [Transform] = []
    out.reserveCapacity(pose.count)
    for i in bones.indices
    {
      let p = bones[i].parent
      out.append(p < 0 ? pose[i] : join(out[p], pose[i]))
    }
    return out
  }

  private static func join(_ parent: Transform,
                           _ local: Transform) -> Transform
  {
    Transform(translation: parent.translation + Turning.rotate(parent.rotation, local.translation),
              rotation: Turning.multiply(parent.rotation, local.rotation))
  }

  /// the axis, x y or z either way along, that a direction lies nearest
  private static func axis(_ v: SIMD3<Double>) -> SIMD3<Double>
  {
    let size = SIMD3(abs(v.x), abs(v.y), abs(v.z))
    if size.x >= size.y, size.x >= size.z { return SIMD3(v.x < 0 ? -1 : 1, 0, 0) }
    if size.y >= size.z { return SIMD3(0, v.y < 0 ? -1 : 1, 0) }
    return SIMD3(0, 0, v.z < 0 ? -1 : 1)
  }
}
