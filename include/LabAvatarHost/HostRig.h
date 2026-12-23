#pragma once

#include <memory>
#include <string>
#include <vector>

#if __has_include(<swift/bridging>)
#include <swift/bridging>
#else
#define SWIFT_UNSAFE_REFERENCE
#endif

namespace KawaiiPhysics {

/// the vectors a host fills to make a rig, named so swift can spell them
using HostNames = std::vector<std::string>;
using HostParents = std::vector<int>;
using HostNumbers = std::vector<double>;

/// a skeleton whose chains of bones swing behind the pose an animation gives them, for hosts that keep their own
/// bones as plain numbers, every transform being seven doubles, translation x y z then rotation quaternion x y z w
class SWIFT_UNSAFE_REFERENCE HostRig {
public:
    /// makes a rig from its bones, each with its parent (-1 for a root) and its rest transform in that parent's space
    static HostRig *create(const std::vector<std::string> &names,
                           const std::vector<int> &parents,
                           const std::vector<double> &rest);

    static void destroy(HostRig *rig);

    /// gravity in the rig's own units a second squared, for every chain added after it
    void setGravity(double x, double y, double z);

    /// adds a chain swinging from the named bone down through all of its children, returning its index
    int addChain(const std::string &root,
                 double damping,
                 double stiffness,
                 double radius,
                 double limitAngle,
                 double worldDampingLocation,
                 double worldDampingRotation);

    /// swings another bone and its children in the same chain, the way a cape or a skirt is many strands moving as one
    void addRoot(int chain, const std::string &root);

    /// holds two bones of a chain at the length they stand apart at rest, so strands side by side stay joined
    void addConstraint(int chain, const std::string &first, const std::string &second);

    /// keeps a chain's bones outside a sphere riding a bone, offset in that bone's space
    void addSphere(int chain, const std::string &bone, double x, double y, double z, double radius);

    /// keeps a chain's bones outside a capsule riding a bone, its axis along the offset rotation's z
    void addCapsule(int chain,
                    const std::string &bone,
                    double x,
                    double y,
                    double z,
                    double qx,
                    double qy,
                    double qz,
                    double qw,
                    double radius,
                    double length);

    /// readies every chain, returning how many found their bones
    int initialize();

    /// forgets how every chain was moving, for a rig placed somewhere new
    void reset();

    /// how many bones the rig has
    int boneCount() const;

    /// swings the chains one frame: `pose` holds every bone's animated local transform and is rewritten with the
    /// swung ones, `world` is where the rig stands in the scene
    void step(double dt, double *pose, const double *world);

    HostRig(const HostRig &) = delete;
    HostRig &operator=(const HostRig &) = delete;

private:
    HostRig();
    ~HostRig();

    struct State;
    std::unique_ptr<State> state;
};

} // namespace KawaiiPhysics
