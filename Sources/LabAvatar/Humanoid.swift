/// a joint of the human body, named as vrm names it
public enum Humanoid: String, CaseIterable, Sendable
{
  case hips
  case spine
  case chest
  case upperChest
  case neck
  case head
  case leftShoulder
  case leftUpperArm
  case leftLowerArm
  case leftHand
  case rightShoulder
  case rightUpperArm
  case rightLowerArm
  case rightHand
  case leftUpperLeg
  case leftLowerLeg
  case leftFoot
  case leftToes
  case rightUpperLeg
  case rightLowerLeg
  case rightFoot
  case rightToes

  /// the joints no body can be posed without
  static let needed: [Humanoid] = [
    .hips,
    .head,
    .leftUpperArm,
    .leftLowerArm,
    .leftHand,
    .rightUpperArm,
    .rightLowerArm,
    .rightHand,
    .leftUpperLeg,
    .leftLowerLeg,
    .leftFoot,
    .rightUpperLeg,
    .rightLowerLeg,
    .rightFoot,
  ]

  /// finds the body's joints among a skeleton's, by what they are called
  public static func named(_ names: [String],
                           parents: [Int]) -> [Int: Humanoid]
  {
    var found: [Int: Humanoid] = [:]
    var taken: Set<Humanoid> = []
    for (i, path) in names.enumerated()
    {
      let name = path.split(separator: "/").last.map(String.init) ?? path
      guard let part = part(name), !taken.contains(part) else { continue }

      found[i] = part
      taken.insert(part)
    }
    return found
  }

  private static func part(_ name: String) -> Humanoid?
  {
    var words: [String] = []
    var word = ""
    for c in name
    {
      if !c.isLetter
      {
        if !word.isEmpty { words.append(word) }
        word = ""
      }
      else if c.isUppercase, let last = word.last, last.isLowercase
      {
        words.append(word)
        word = String(c)
      }
      else
      {
        word.append(c)
      }
    }
    if !word.isEmpty { words.append(word) }
    words = words.map { $0.lowercased() }

    var left: Bool?
    words.removeAll
    { word in
      switch word
      {
        case "l", "left": left = true
        case "r", "right": left = false
        // the prefixes of the rigs that name every joint after the kit it came from
        case "mixamorig", "bip", "def", "j", "c", "jnt", "joint": break
        default: return false
      }
      return true
    }

    let bone = words.joined()
    switch bone
    {
      case "hips", "hip", "pelvis": return left == nil ? .hips : nil
      case "spine": return .spine
      case "chest": return .chest
      case "upperchest": return .upperChest
      case "neck": return .neck
      case "head": return .head
      default: break
    }

    guard let left else { return nil }

    switch bone
    {
      case "clavicle", "shoulder", "collar": return left ? .leftShoulder : .rightShoulder
      case "upperarm", "uparm", "arm": return left ? .leftUpperArm : .rightUpperArm
      case "forearm", "lowerarm", "elbow": return left ? .leftLowerArm : .rightLowerArm
      case "hand", "wrist": return left ? .leftHand : .rightHand
      case "thigh", "upperleg", "upleg": return left ? .leftUpperLeg : .rightUpperLeg
      case "calf", "lowerleg", "shin", "leg", "knee": return left ? .leftLowerLeg : .rightLowerLeg
      case "foot", "ankle": return left ? .leftFoot : .rightFoot
      case "toe", "toes", "toebase", "ball": return left ? .leftToes : .rightToes
      default: return nil
    }
  }
}
