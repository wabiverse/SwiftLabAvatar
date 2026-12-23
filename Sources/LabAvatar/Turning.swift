/// vectors and quaternions x y z w, just enough to carry a pose between a skeleton and the solver
enum Turning
{
  static func multiply(_ a: SIMD4<Double>,
                       _ b: SIMD4<Double>) -> SIMD4<Double>
  {
    SIMD4(a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
          a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
          a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z)
  }

  static func inverse(_ q: SIMD4<Double>) -> SIMD4<Double>
  {
    SIMD4(-q.x, -q.y, -q.z, q.w)
  }

  static func rotate(_ q: SIMD4<Double>,
                     _ v: SIMD3<Double>) -> SIMD3<Double>
  {
    let u = SIMD3(q.x, q.y, q.z)
    let t = 2 * cross(u, v)
    return v + q.w * t + cross(u, t)
  }

  static func cross(_ a: SIMD3<Double>,
                    _ b: SIMD3<Double>) -> SIMD3<Double>
  {
    SIMD3(a.y * b.z - a.z * b.y,
          a.z * b.x - a.x * b.z,
          a.x * b.y - a.y * b.x)
  }

  static func length(_ v: SIMD3<Double>) -> Double
  {
    (v * v).sum().squareRoot()
  }

  static func unit(_ v: SIMD3<Double>) -> SIMD3<Double>
  {
    let length = length(v)
    return length > 1e-12 ? v / length : v
  }

  static func unit(_ q: SIMD4<Double>) -> SIMD4<Double>
  {
    let length = (q * q).sum().squareRoot()
    return length > 1e-12 ? q / length : SIMD4(0, 0, 0, 1)
  }

  /// the shortest turn that takes one direction to another
  static func aim(_ from: SIMD3<Double>,
                  _ to: SIMD3<Double>) -> SIMD4<Double>
  {
    let a = unit(from)
    let b = unit(to)
    let along = (a * b).sum()
    if along < -0.999999
    {
      let side = abs(a.x) < 0.9 ? SIMD3(1.0, 0, 0) : SIMD3(0, 1.0, 0)
      let axis = unit(cross(a, side))
      return SIMD4(axis.x, axis.y, axis.z, 0)
    }

    let axis = cross(a, b)
    return unit(SIMD4(axis.x, axis.y, axis.z, 1 + along))
  }

  /// the turn whose axes x y z point along three directions at right angles
  static func axes(_ x: SIMD3<Double>,
                   _ y: SIMD3<Double>,
                   _ z: SIMD3<Double>) -> SIMD4<Double>
  {
    let trace = x.x + y.y + z.z
    if trace > 0
    {
      return unit(SIMD4(y.z - z.y, z.x - x.z, x.y - y.x, 1 + trace))
    }
    if x.x > y.y, x.x > z.z
    {
      return unit(SIMD4(1 + x.x - y.y - z.z, y.x + x.y, z.x + x.z, y.z - z.y))
    }
    if y.y > z.z
    {
      return unit(SIMD4(y.x + x.y, 1 + y.y - x.x - z.z, z.y + y.z, z.x - x.z))
    }
    return unit(SIMD4(z.x + x.z, z.y + y.z, 1 + z.z - x.x - y.y, x.y - y.x))
  }
}
