
#pragma once

#include "matrix.hpp"

#include <algorithm>
#include <vector>
#include <cmath>
#include <stdexcept>

namespace qkrt
{
    class InverseKin
    {
    private:

        // Robot configuration
        static constexpr int NUM_JOINTS = 6;

        // IK solver settings
        static constexpr int MAX_ITERS = 100;
        static constexpr double TOLERANCE = 1e-6;
        static constexpr double ALPHA = 0.5;

        // DH parameters
        struct DHParameters
        {
            double a;            // Link length
            double alpha;        // Link twist
            double d;            // Link offset
            double thetaOffset;  // Joint angle offset
        };

        // DH table (placeholder values)
        // Replace these with the physical robot's measured DH parameters.
        inline static constexpr DHParameters DH_TABLE[NUM_JOINTS] =
        {
            {0.0, 0.0, 0.0, 0.0},
            {0.0, 0.0, 0.0, 0.0},
            {0.0, 0.0, 0.0, 0.0},
            {0.0, 0.0, 0.0, 0.0},
            {0.0, 0.0, 0.0, 0.0},
            {0.0, 0.0, 0.0, 0.0}
        };

        // Current joint angles (radians)
        std::vector<double> currentJointAngles;

        // End-effector pose
        struct Pose
        {
            Matrix position; // 3x1 position vector
            Matrix rotation; // 3x3 rotation matrix
        };

        // Joint coordinate frame
        struct JointFrame
        {
            Matrix origin; // Joint origin in base coordinates (3x1)
            Matrix axis;   // Joint rotation axis in base coordinates (3x1)
        };

        // Stores joint origins and axes for Jacobian calculation
        std::vector<JointFrame> jointFrames;

        // Creates a 3x1 vector
        Matrix createVector3(
            double x,
            double y,
            double z
        );

        // Calculates the cross product of two 3x1 vectors
        Matrix crossProduct(
            const Matrix& a,
            const Matrix& b
        );

        // Creates a 4x4 DH transformation matrix
        Matrix createDHTransform(
            const DHParameters& dh,
            double jointAngle
        );

        // Extracts position from a 4x4 transformation matrix
        Matrix extractPosition(
            const Matrix& transform
        );

        // Extracts rotation from a 4x4 transformation matrix
        Matrix extractRotation(
            const Matrix& transform
        );

        // Converts a 3x3 rotation matrix to ZYX roll, pitch, yaw
        std::vector<double> rotationToRPY(
            const Matrix& rotation
        );

        // Calculates the difference between target and current pose
        Matrix calculatePoseError(
            const Pose& targetPose,
            const Pose& currentPose
        );

        // Calculates the complete 6x6 Jacobian
        Matrix calculateJacobian(
            const Matrix& endEffectorPosition
        );

        // Calculates one 6x1 Jacobian column.
        // jointFrame must contain the frame BEFORE that joint's rotation.
        Matrix calculateJacobianColumn(
            const JointFrame& jointFrame,
            const Matrix& endEffectorPosition
        );

        // Stores the origin and Z-axis of the parent joint frame.
        // Called during forward kinematics before applying each joint transform.
        void storeJointFrame(
            const Matrix& transform
        );

        // Updates current joint angles using calculated corrections
        void updateJointAngles(
            const std::vector<double>& corrections,
            double alpha
        );

    public:

        // Result returned by SVD
        struct SVDResult
        {
            Matrix U;   // Left singular vectors
            Matrix S;   // Diagonal matrix of singular values
            Matrix V;  // Transpose of the right singular vectors (V)
        };

        // Constructor
        InverseKin(
            const std::vector<double>& jointAngles
        );

        // Main inverse kinematics solver
        std::vector<double> solve(
            double x,
            double y,
            double z,
            double roll,
            double pitch,
            double yaw
        );

        // Calculates forward kinematics and returns the final 4x4 transform.
        // Also stores joint origins and axes for Jacobian calculation.
        Matrix forwardKinematics(
            const std::vector<double>& jointAngles
        );

        // Singular Value Decomposition
        SVDResult svdMatrix(
            const Matrix& m1
        );

        // Calculates the pseudoinverse of the singular value matrix.
        // Small singular values should be thresholded to avoid instability.
        Matrix calcSigmaPlus(
            const Matrix& S
        );

        // Calculates the Jacobian pseudoinverse.
        // J+ = V * Sigma+ * U^T
        Matrix calcPseudoInverse(
            const Matrix& V,
            const Matrix& sigmaPlus,
            const Matrix& UT
        );

        // Calculates joint corrections using the pseudoinverse.
        // For a 6-DOF arm:
        // pseudoInverse: 6x6
        // errorVector: 6 elements
        // returns: 6 joint corrections
        std::vector<double> calcJointCorrections(
            const Matrix& pseudoInverse,
            const std::vector<double>& errorVector
        );

        // Returns the current joint angles (radians)
        const std::vector<double>& getJointAngles() const;
    };
}
