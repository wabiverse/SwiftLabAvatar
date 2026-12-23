#pragma once

#include <memory>
#include <string>
#include <vector>

#if __has_include(<swift/bridging>)
#include <swift/bridging>
#else
#define SWIFT_UNSAFE_REFERENCE
#endif

namespace AvatarHost {

/// the vectors a host fills to make an avatar, named so swift can spell them
using HostNames = std::vector<std::string>;
using HostParents = std::vector<int>;
using HostNumbers = std::vector<double>;

/// a character's body, posed by solving for all of its joints at once
///
/// The host gives its bones in the frame LabAvatar's joint limits are measured in: meters, y up, facing -z, standing in
/// a t pose where every joint is unturned. Turns are quaternions x y z w, and a pose is seven doubles a joint,
/// translation x y z then rotation, in its parent's space going in and in the avatar's space coming out.
class SWIFT_UNSAFE_REFERENCE HostAvatar {
public:
    /// makes an avatar from its joints, parents before children, each with its vrm humanoid name or an empty one, or
    /// returns null when they make no body
    static HostAvatar *create(const std::vector<std::string> &names,
                              const std::vector<std::string> &humanoids,
                              const std::vector<int> &parents,
                              const std::vector<double> &offsets);

    static void destroy(HostAvatar *avatar);

    int jointCount() const;

    /// starts from a pose, which every solve after it strays from only as far as the targets ask
    void start(const double *pose);

    /// how hard a joint holds the turn it began with, and for the hips the place
    void setStiffness(int joint, double turn, double place);

    void clearTargets();

    /// pulls a joint toward a place
    void addPosition(int joint, double x, double y, double z, double weight);

    /// turns a joint toward an orientation in the avatar's space
    void addOrientation(int joint, double x, double y, double z, double w, double weight);

    /// turns a joint so that a direction of its own points at a place
    void addAim(int joint, double dx, double dy, double dz, double x, double y, double z, double weight);

    /// keeps the center of mass over a place on the ground
    void setBalance(double x, double z, double weight);

    /// solves for the targets, from the last pose solved, and writes the pose of every joint in the avatar's space,
    /// returning how many steps it took or -1 when it found none
    int solve(bool limits, double *pose);

    /// where the center of mass of the last pose solved is, as three doubles
    void centerOfMass(double *point) const;

    HostAvatar(const HostAvatar &) = delete;
    HostAvatar &operator=(const HostAvatar &) = delete;

private:
    HostAvatar();
    ~HostAvatar();

    struct State;
    std::unique_ptr<State> state;
};

} // namespace AvatarHost
