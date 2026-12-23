import CxxStdlib
import LabAvatarHost

/// a skeleton whose chains of bones, hair, tails, robes and capes, swing behind the pose an animation gives them
public final class KawaiiRig
{
  /// a bone of the rig, its parent's index or -1 for a root, and where it rests in its parent's space
  public struct Bone: Equatable, Sendable
  {
    public var name: String
    public var parent: Int
    public var rest: Transform

    public init(name: String,
                parent: Int,
                rest: Transform)
    {
      self.name = name
      self.parent = parent
      self.rest = rest
    }
  }

  /// a place and a turn, the turn a quaternion as x y z w
  public struct Transform: Equatable, Sendable
  {
    public var translation: SIMD3<Double>
    public var rotation: SIMD4<Double>

    public init(translation: SIMD3<Double> = .zero,
                rotation: SIMD4<Double> = SIMD4(0, 0, 0, 1))
    {
      self.translation = translation
      self.rotation = rotation
    }

    public static let identity = Transform()
  }

  /// how a chain swings, in the rig's own units
  public struct Settings: Equatable, Sendable
  {
    /// how quickly its swing dies away, 0 to 1
    public var damping: Double
    /// how hard it pulls back toward its animated pose, 0 to 1
    public var stiffness: Double
    /// how thick each bone is against the colliders
    public var radius: Double
    /// how far a bone may turn from its animated pose, in degrees, 0 for no limit
    public var limitAngle: Double
    /// how much of the rig's own movement through the world the chain ignores, 0 to 1
    public var worldDampingLocation: Double
    public var worldDampingRotation: Double

    public init(damping: Double = 0.1,
                stiffness: Double = 0.05,
                radius: Double = 0.03,
                limitAngle: Double = 0,
                worldDampingLocation: Double = 0.8,
                worldDampingRotation: Double = 0.8)
    {
      self.damping = damping
      self.stiffness = stiffness
      self.radius = radius
      self.limitAngle = limitAngle
      self.worldDampingLocation = worldDampingLocation
      self.worldDampingRotation = worldDampingRotation
    }
  }

  private let rig: KawaiiPhysics.HostRig
  public let bones: [Bone]
  private var buffer: [Double]

  public init(bones: [Bone],
              gravity: SIMD3<Double> = SIMD3(0, -9.8, 0))
  {
    self.bones = bones
    var rest: [Double] = []
    rest.reserveCapacity(bones.count * 7)
    for bone in bones
    {
      rest += Self.flat(bone.rest)
    }
    buffer = rest
    var names = KawaiiPhysics.HostNames()
    var parents = KawaiiPhysics.HostParents()
    var flat = KawaiiPhysics.HostNumbers()
    for bone in bones
    {
      names.push_back(std.string(bone.name))
      parents.push_back(Int32(bone.parent))
    }
    for v in rest
    {
      flat.push_back(v)
    }
    rig = KawaiiPhysics.HostRig.create(names, parents, flat)
    rig.setGravity(gravity.x, gravity.y, gravity.z)
  }

  deinit
  {
    KawaiiPhysics.HostRig.destroy(rig)
  }

  /// adds a chain swinging from a bone down through all its children, returning its index, nil when the bone is unknown
  @discardableResult
  public func addChain(root: String,
                       _ settings: Settings = Settings()) -> Int?
  {
    guard bones.contains(where: { $0.name == root }) else { return nil }

    let chain = rig.addChain(std.string(root),
                             settings.damping,
                             settings.stiffness,
                             settings.radius,
                             settings.limitAngle,
                             settings.worldDampingLocation,
                             settings.worldDampingRotation)
    return Int(chain)
  }

  /// swings another bone and its children in a chain, as one of the strands of a cape or a skirt
  public func addRoot(chain: Int,
                      root: String)
  {
    rig.addRoot(Int32(chain), std.string(root))
  }

  /// holds two bones of a chain the length apart they stand at rest, so strands side by side stay joined
  public func addConstraint(chain: Int,
                            _ first: String,
                            _ second: String)
  {
    rig.addConstraint(Int32(chain), std.string(first), std.string(second))
  }

  /// keeps a chain's bones outside a sphere riding a bone
  public func addSphere(chain: Int,
                        bone: String,
                        offset: SIMD3<Double> = .zero,
                        radius: Double)
  {
    rig.addSphere(Int32(chain), std.string(bone), offset.x, offset.y, offset.z, radius)
  }

  /// keeps a chain's bones outside a capsule riding a bone, lying along the offset turn's z
  public func addCapsule(chain: Int,
                         bone: String,
                         offset: Transform = .identity,
                         radius: Double,
                         length: Double)
  {
    let t = offset.translation
    let q = offset.rotation
    rig.addCapsule(Int32(chain), std.string(bone), t.x, t.y, t.z, q.x, q.y, q.z, q.w, radius, length)
  }

  /// readies the chains once they are all added, returning how many found their bones
  @discardableResult
  public func initialize() -> Int
  {
    Int(rig.initialize())
  }

  /// forgets how the chains were moving, for a rig placed somewhere new
  public func reset()
  {
    rig.reset()
  }

  /// swings the chains one frame behind the animated local pose of every bone, and gives back the swung pose
  public func step(_ dt: Double,
                   pose: [Transform],
                   world: Transform = .identity) -> [Transform]
  {
    precondition(pose.count == bones.count, "a pose needs one transform for every bone")
    for (i, t) in pose.enumerated()
    {
      Self.store(t, &buffer, at: i * 7)
    }
    let place = Self.flat(world)
    buffer.withUnsafeMutableBufferPointer
    { pose in
      place.withUnsafeBufferPointer
      { world in
        rig.step(dt, pose.baseAddress, world.baseAddress)
      }
    }
    return (0 ..< bones.count).map { Self.load(buffer, at: $0 * 7) }
  }

  private static func flat(_ t: Transform) -> [Double]
  {
    [
      t.translation.x,
      t.translation.y,
      t.translation.z,
      t.rotation.x,
      t.rotation.y,
      t.rotation.z,
      t.rotation.w,
    ]
  }

  private static func store(_ t: Transform,
                            _ buffer: inout [Double],
                            at i: Int)
  {
    buffer[i] = t.translation.x
    buffer[i + 1] = t.translation.y
    buffer[i + 2] = t.translation.z
    buffer[i + 3] = t.rotation.x
    buffer[i + 4] = t.rotation.y
    buffer[i + 5] = t.rotation.z
    buffer[i + 6] = t.rotation.w
  }

  private static func load(_ buffer: [Double],
                           at i: Int) -> Transform
  {
    Transform(translation: SIMD3(buffer[i], buffer[i + 1], buffer[i + 2]),
              rotation: SIMD4(buffer[i + 3], buffer[i + 4], buffer[i + 5], buffer[i + 6]))
  }
}
