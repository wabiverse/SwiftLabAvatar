#include "LabAvatarHost/HostAvatar.h"

#include <LabAvatar/RigModel.h>
#include <MomentumLib/Pose/Constraints.h>
#include <MomentumLib/Solver/GaussNewtonSolver.h>
#include <MomentumLib/Solver/SkeletonSolverFunction.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <limits>

namespace AvatarHost {

namespace {

using namespace Momentum;
using namespace LabAvatar;

Vec3 readPlace(const double *v) { return Vec3{v[0], v[1], v[2]}; }

Quat readTurn(const double *v) { return Quat{v[0], v[1], v[2], v[3]}.normalized(); }

/// the angles x y z of a turn made as z * y * x, which is how a joint's parameters turn it
std::array<double, 3> angles(const Quat &turn)
{
    const Mat3 m = turn.toMat3();
    const Vec3 x = m.col(0);
    const Vec3 y = m.col(1);
    const Vec3 z = m.col(2);
    const double across = std::hypot(x.x, x.y);
    if (across < 1e-7) {
        return {std::atan2(-z.y, y.y), std::atan2(-x.z, across), 0};
    }
    return {std::atan2(y.z, z.z), std::atan2(-x.z, across), std::atan2(x.y, x.x)};
}

double outside(double value, double low, double high)
{
    return std::max({0.0, low - value, value - high});
}

/// one joint's columns in the solver's parameters, or -1 where the joint is rigid
struct Columns {
    int turn = -1;
    int place = -1;
};

} // namespace

struct HostAvatar::State {
    Character character;
    /// the limits as the anatomy has them, before a pose widened them
    ParameterLimits anatomy;
    std::vector<Columns> columns;
    /// the joints that bend one way only
    std::vector<bool> hinges;
    std::vector<double> stiffness;
    ModelParameters start;
    ModelParameters now;

    std::vector<PositionConstraint> positions;
    std::vector<OrientationConstraint> orientations;
    std::vector<AimConstraint> aims;
    Vec3 balance{};
    double balanceWeight = 0;

    SkeletonState pose(const ModelParameters &parameters, bool derivatives) const
    {
        SkeletonState out;
        out.set(character.parameterTransform.apply(parameters), character.skeleton, derivatives);
        return out;
    }

    ParameterLimit *limit(int joint, int axis)
    {
        for (ParameterLimit &limit : character.parameterLimits) {
            if (static_cast<int>(limit.jointIndex) == joint && static_cast<int>(limit.jointParameter) == RX + axis) return &limit;
        }
        return nullptr;
    }

    CenterOfMassConstraint mass() const
    {
        CenterOfMassConstraint out;
        for (const JointPhysicalProperties &part : character.physicalProperties) {
            if (part.mass <= 0 || part.jointIndex < 0) continue;
            out.jointIndices.push_back(part.jointIndex);
            out.masses.push_back(part.mass);
            out.offsets.push_back(part.centerOfMassOffset);
        }
        return out;
    }

    /// puts each part's mass halfway along its bone
    void centerMass()
    {
        const auto &joints = character.skeleton.joints;
        for (JointPhysicalProperties &part : character.physicalProperties) {
            Vec3 sum{};
            int count = 0;
            for (const Joint &joint : joints) {
                if (joint.parent != part.jointIndex) continue;
                sum += joint.translationOffset;
                ++count;
            }
            part.centerOfMassOffset = count > 0 ? sum / (2.0 * count) : Vec3{};
        }
    }
};

HostAvatar::HostAvatar() : state(std::make_unique<State>()) {}

HostAvatar::~HostAvatar() = default;

HostAvatar *HostAvatar::create(const std::vector<std::string> &names,
                               const std::vector<std::string> &humanoids,
                               const std::vector<int> &parents,
                               const std::vector<double> &offsets)
{
    const size_t count = names.size();
    if (count == 0 || humanoids.size() != count || parents.size() != count || offsets.size() != count * 3) return nullptr;

    RigSource source;
    source.name = "avatar";
    for (size_t i = 0; i < count; ++i) {
        SourceBone bone;
        // the host already knows which of its bones swing, so no name may read as one of LabAvatar's accessory chains
        bone.name = "joint " + names[i];
        bone.parent = parents[i];
        bone.translation = readPlace(offsets.data() + i * 3);
        bone.humanoidName = humanoids[i];
        source.bones.push_back(std::move(bone));
    }

    RigModel model;
    std::string error;
    try {
        if (!model.build(source, error)) return nullptr;
    } catch (const std::exception &) {
        return nullptr;
    }

    auto *avatar = new HostAvatar();
    State &s = *avatar->state;
    s.character = model.character();

    // LabAvatar turns the hips but never moves them, and a body that can't move them can't crouch or shift its weight,
    // so three more parameters carry the hips through space
    ParameterTransform &transform = s.character.parameterTransform;
    const int turns = transform.numModelParameters();
    int hips = -1;
    for (const BoneInfo &info : model.boneInfo()) {
        if (info.humanoidName == "hips") hips = info.momentumJoint;
    }
    if (hips < 0 || static_cast<size_t>(model.momentumJointCount()) != count) {
        destroy(avatar);
        return nullptr;
    }

    SparseRowMatrix wider(transform.numJointParameters(), turns + 3);
    s.columns.resize(count);
    for (const std::string &part : humanoids) {
        s.hinges.push_back(part.ends_with("LowerArm") || part.ends_with("LowerLeg"));
    }
    for (int row = 0; row < transform.numJointParameters(); ++row) {
        for (const auto &[column, value] : transform.transform.row(row)) {
            wider.set(row, column, value);
            if (row % 7 == RX) s.columns[row / 7].turn = column;
        }
    }
    s.columns[hips].place = turns;
    for (int axis = 0; axis < 3; ++axis) {
        wider.set(hips * 7 + axis, turns + axis, 1);
        transform.names.push_back(std::string("hips_") + kJointParameterNames[axis]);
    }
    transform.transform = std::move(wider);
    transform.rebuildActiveJointParams();

    // a character may face any way it likes, so nothing limits how its hips are turned
    auto &limits = s.character.parameterLimits;
    limits.erase(std::remove_if(limits.begin(),
                                limits.end(),
                                [&](const ParameterLimit &limit) { return static_cast<int>(limit.jointIndex) == hips; }),
                 limits.end());
    s.anatomy = limits;
    s.stiffness.assign(static_cast<size_t>(turns) + 3, 0.02);
    s.start.assign(static_cast<size_t>(turns) + 3, 0);
    s.now = s.start;
    s.centerMass();
    return avatar;
}

void HostAvatar::destroy(HostAvatar *avatar) { delete avatar; }

int HostAvatar::jointCount() const { return static_cast<int>(state->columns.size()); }

void HostAvatar::start(const double *pose)
{
    State &s = *state;
    s.character.parameterLimits = s.anatomy;
    for (int j = 0; j < jointCount(); ++j) {
        const double *v = pose + j * 7;
        Joint &joint = s.character.skeleton.joints[j];
        joint.translationOffset = readPlace(v);
        const Quat turn = readTurn(v + 3);
        const Columns columns = s.columns[j];
        if (columns.place >= 0) {
            for (int axis = 0; axis < 3; ++axis) s.start[columns.place + axis] = 0;
        }
        if (columns.turn < 0) {
            joint.preRotation = turn;
            continue;
        }

        // two sets of angles make every turn, and the one that breaks the limits least is the one the body made it with
        joint.preRotation = Quat::identity();
        const std::array<double, 3> one = angles(turn);
        const std::array<double, 3> two{one[0] + kPi, kPi - one[1], one[2] + kPi};
        std::array<double, 3> best = one;
        double least = std::numeric_limits<double>::infinity();
        for (std::array<double, 3> each : {one, two}) {
            double off = 0;
            for (int axis = 0; axis < 3; ++axis) {
                each[axis] = std::remainder(each[axis], 2 * kPi);
                if (const ParameterLimit *limit = s.limit(j, axis)) {
                    off += outside(each[axis], limit->limits.x, limit->limits.y);
                }
            }
            if (off < least - 1e-9) {
                least = off;
                best = each;
            }
        }

        // a pose already past a limit keeps what it has, so touching a character never snaps it back inside
        for (int axis = 0; axis < 3; ++axis) {
            s.start[columns.turn + axis] = best[axis];
            if (ParameterLimit *limit = s.limit(j, axis)) {
                limit->limits.x = std::min(limit->limits.x, best[axis]);
                limit->limits.y = std::max(limit->limits.y, best[axis]);
            }
        }
    }
    s.now = s.start;

    // a limb pulled out dead straight has no way to shorten that a solver can feel, so the search starts with every
    // elbow and knee a little bent the way it goes, and the pose begun with still draws it back
    for (int j = 0; j < jointCount(); ++j) {
        if (s.columns[j].turn < 0 || !s.hinges[j]) continue;
        for (int axis = 0; axis < 3; ++axis) {
            const ParameterLimit *limit = s.limit(j, axis);
            if (limit == nullptr || limit->limits.y - limit->limits.x < 1.5) continue;
            const double toward = limit->limits.x + limit->limits.y > 0 ? 0.15 : -0.15;
            double &angle = s.now[s.columns[j].turn + axis];
            if (std::abs(angle) < 0.15) angle = toward;
        }
    }
    s.centerMass();
}

void HostAvatar::setStiffness(int joint, double turn, double place)
{
    if (joint < 0 || joint >= jointCount()) return;
    const Columns columns = state->columns[joint];
    for (int axis = 0; axis < 3; ++axis) {
        if (columns.turn >= 0) state->stiffness[columns.turn + axis] = turn;
        if (columns.place >= 0) state->stiffness[columns.place + axis] = place;
    }
}

void HostAvatar::clearTargets()
{
    state->positions.clear();
    state->orientations.clear();
    state->aims.clear();
    state->balanceWeight = 0;
}

void HostAvatar::addPosition(int joint, double x, double y, double z, double weight)
{
    if (joint < 0 || joint >= jointCount()) return;
    PositionConstraint constraint;
    constraint.parent = joint;
    constraint.target = Vec3{x, y, z};
    constraint.weight = weight;
    state->positions.push_back(constraint);
}

void HostAvatar::addOrientation(int joint, double x, double y, double z, double w, double weight)
{
    if (joint < 0 || joint >= jointCount()) return;
    OrientationConstraint constraint;
    constraint.parent = joint;
    constraint.target = Quat{x, y, z, w}.normalized();
    constraint.weight = weight;
    state->orientations.push_back(constraint);
}

void HostAvatar::addAim(int joint, double dx, double dy, double dz, double x, double y, double z, double weight)
{
    if (joint < 0 || joint >= jointCount()) return;
    AimConstraint constraint;
    constraint.parent = joint;
    constraint.localDir = Vec3{dx, dy, dz};
    constraint.globalTarget = Vec3{x, y, z};
    constraint.weight = weight;
    state->aims.push_back(constraint);
}

void HostAvatar::setBalance(double x, double z, double weight)
{
    state->balance = Vec3{x, 0, z};
    state->balanceWeight = weight;
}

int HostAvatar::solve(bool limits, double *pose)
{
    State &s = *state;
    try {
        SkeletonSolverFunction function(s.character);
        if (!s.positions.empty()) {
            auto positions = std::make_shared<PositionErrorFunction>();
            positions->setConstraints(s.positions);
            function.addErrorFunction(positions);
        }
        if (!s.orientations.empty()) {
            auto orientations = std::make_shared<OrientationErrorFunction>();
            orientations->setConstraints(s.orientations);
            function.addErrorFunction(orientations);
        }
        if (!s.aims.empty()) {
            auto aims = std::make_shared<AimErrorFunction>();
            aims->setConstraints(s.aims);
            function.addErrorFunction(aims);
        }
        if (s.balanceWeight > 0) {
            CenterOfMassConstraint mass = s.mass();
            mass.target = s.balance;
            mass.weight = s.balanceWeight;
            mass.projectToPlane = true;
            auto balance = std::make_shared<CenterOfMassErrorFunction>();
            balance->addConstraint(mass);
            function.addErrorFunction(balance);
        }
        if (limits) {
            auto held = std::make_shared<LimitErrorFunction>(s.character.parameterLimits);
            held->setWeight(10);
            function.addErrorFunction(held);
        }
        auto prior = std::make_shared<ParameterPriorErrorFunction>();
        for (size_t i = 0; i < s.start.size(); ++i) {
            prior->addConstraint(i, s.start[i], s.stiffness[i]);
        }
        function.addErrorFunction(prior);

        SolverOptions options;
        options.maxIterations = 24;
        options.threshold = 1e-4;
        options.regularization = 1e-5;
        ModelParameters solved = s.now;
        const SolverResult result = GaussNewtonSolver(options).solve(solved, function);
        const SkeletonState posed = s.pose(solved, false);
        if (!std::isfinite(result.error) || !posed.allFinite()) return -1;

        s.now = solved;
        for (int j = 0; j < jointCount(); ++j) {
            const Transform &t = posed.jointStates[j].transform;
            double *v = pose + j * 7;
            v[0] = t.translation.x;
            v[1] = t.translation.y;
            v[2] = t.translation.z;
            v[3] = t.rotation.x;
            v[4] = t.rotation.y;
            v[5] = t.rotation.z;
            v[6] = t.rotation.w;
        }
        return result.iterations;
    } catch (const std::exception &) {
        return -1;
    }
}

void HostAvatar::centerOfMass(double *point) const
{
    const SkeletonState posed = state->pose(state->now, false);
    const CenterOfMassConstraint mass = state->mass();
    Vec3 sum{};
    double total = 0;
    for (size_t i = 0; i < mass.jointIndices.size(); ++i) {
        sum += posed.jointStates[mass.jointIndices[i]].transform.transformPoint(mass.offsets[i]) * mass.masses[i];
        total += mass.masses[i];
    }
    if (total > 0) sum = sum / total;
    point[0] = sum.x;
    point[1] = sum.y;
    point[2] = sum.z;
}

} // namespace AvatarHost
