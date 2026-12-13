#include "inverse_kin.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace qkrt
{
    InverseKin::InverseKin(const std::vector<double>& jointAngles)
    {
        if (jointAngles.size() != NUM_JOINTS)
        {
            throw std::invalid_argument("Exactly 6 joint angles are required");
        }

        currentJointAngles = jointAngles;
    }


/// @brief 
/// @param x 
/// @param y 
/// @param z 
/// @param roll 
/// @param pitch 
/// @param yaw 
/// @return 
std::vector<double> InverseKin::solve(
    double x,
    double y,
    double z,
    double roll,
    double pitch,
    double yaw
)
{
    // Step 1: Validate target pose.
    if (!std::isfinite(x) || !std::isfinite(y) ||
        !std::isfinite(z) || !std::isfinite(roll) ||
        !std::isfinite(pitch) || !std::isfinite(yaw))
    {
        throw std::invalid_argument(
            "Target pose values must be finite."
        );
    }

    // Step 2: Construct the target rotation matrix.
    // Uses ZYX Euler angles: R = Rz(yaw) * Ry(pitch) * Rx(roll).

    const double cr = std::cos(roll);
    const double sr = std::sin(roll);
    const double cp = std::cos(pitch);
    const double sp = std::sin(pitch);
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);

    Matrix targetRotation(3, 3);

    targetRotation(0, 0) = cy * cp;
    targetRotation(0, 1) = cy * sp * sr - sy * cr;
    targetRotation(0, 2) = cy * sp * cr + sy * sr;

    targetRotation(1, 0) = sy * cp;
    targetRotation(1, 1) = sy * sp * sr + cy * cr;
    targetRotation(1, 2) = sy * sp * cr - cy * sr;

    targetRotation(2, 0) = -sp;
    targetRotation(2, 1) = cp * sr;
    targetRotation(2, 2) = cp * cr;

    // Step 3: Construct target pose.
    // Both matrices must be initialized because Matrix has no
    // default constructor.
    Pose targetPose{
        createVector3(x, y, z),
        targetRotation
    };

    // Step 4: Iteratively solve inverse kinematics.
    for (int iteration = 0; iteration < MAX_ITERS; ++iteration)
    {
        // Calculate current end-effector transformation.
        Matrix currentTransform =
            forwardKinematics(currentJointAngles);

        // Extract current position and orientation.
        Pose currentPose{
            extractPosition(currentTransform),
            extractRotation(currentTransform)
        };

        // Step 5: Calculate the 6x1 pose error.
        Matrix errorMatrix =
            calculatePoseError(targetPose, currentPose);

        // Step 6: Calculate position and orientation error magnitudes.
        double positionError = 0.0;
        double orientationError = 0.0;

        for (int i = 0; i < 3; ++i)
        {
            positionError +=
                errorMatrix(i, 0) * errorMatrix(i, 0);

            orientationError +=
                errorMatrix(i + 3, 0) * errorMatrix(i + 3, 0);
        }

        positionError = std::sqrt(positionError);
        orientationError = std::sqrt(orientationError);

        // Step 7: Check whether the target pose has been reached.
        if (positionError < 1e-4 &&
            orientationError < 1e-3)
        {
            return currentJointAngles;
        }

        // Step 8: Calculate the Jacobian.
        Matrix jacobian =
            calculateJacobian(currentPose.position);

        // Step 9: Calculate the singular value decomposition.
        // J = U * S * V^T
        SVDResult svd = svdMatrix(jacobian);

        // Step 10: Calculate the inverse singular value matrix.
        Matrix sigmaPlus = calcSigmaPlus(svd.S);

        // Step 11: Calculate the Jacobian pseudoinverse.
        // J+ = V * Sigma+ * U^T
        Matrix pseudoInverse = calcPseudoInverse(
            svd.V,
            sigmaPlus,
            svd.U.transpose()
        );

        // Step 12: Convert the error matrix into a vector.
        std::vector<double> errorVector(6);

        for (int i = 0; i < 6; ++i)
        {
            errorVector[i] = errorMatrix(i, 0);
        }

        // Step 13: Calculate joint angle corrections.
        // deltaQ = J+ * error
        std::vector<double> corrections =
            calcJointCorrections(pseudoInverse, errorVector);

        // Step 14: Update joint angles.
        // q_new = q_old + alpha * deltaQ
        updateJointAngles(corrections, ALPHA);
    }

    // Step 15: Report failure if the solver did not converge.
    throw std::runtime_error(
        "Inverse kinematics failed to converge."
    );
}


    
    /// @brief This is an interative method to find the eiginvalues and eiginvectors of a 
    ///symmetric matrix.
    /// @param A matrix is AA^T, symmetric matrix
    /// @param V Constructed blank matrix stores the eiginvectors
    /// @param n number of rows and columns 
    static void jacobiEigen(
     qkrt::Matrix& A,
     qkrt::Matrix& V,
     int n
    )
    {
            const int maxSweeps = 100;
            const double tolerance = 1e-12;

            // Start with the identity matrix for the eigenvectors.
            V = Matrix::identity(n);

            if (n < 2)
            {
                return;
            }

            for (int sweep = 0; sweep < maxSweeps; ++sweep)
            {
                // Find the largest entry to establish the matrix scale.
                double scale = 0.0;

                for (int i = 0; i < n; ++i)
                {
                    for (int j = 0; j < n; ++j)
                    {
                        scale = std::max(scale, std::abs(A(i, j)));
                    }
                }

                // A zero matrix is already diagonal.
                if (scale == 0.0)
                {
                    return;
                }

                // Use a slightly looser skip threshold than the
                // final convergence test, so skipped rotations
                // are less likely to prevent convergence.
                const double skipTolerance = 10.0 * tolerance * scale;

                // Visit every pair during this sweep.
                for (int p = 0; p < n - 1; ++p)
                {
                    for (int q = p + 1; q < n; ++q)
                    {
                        const double apq = A(p, q);

                        if (std::abs(apq) <= skipTolerance)
                        {
                            continue;
                        }

                        const double app = A(p, p);
                        const double aqq = A(q, q);

                        // Compute the angle for the Jacobi rotation.
                        const double angle = 0.5 * std::atan2(
                            2.0 * apq,
                            aqq - app
                        );

                        const double c = std::cos(angle);
                        const double s = std::sin(angle);

                        // Update entries outside rows/columns p and q.
                        for (int k = 0; k < n; ++k)
                        {
                            if (k == p || k == q)
                            {
                                continue;
                            }

                            const double akp = A(k, p);
                            const double akq = A(k, q);

                            A(k, p) = c * akp - s * akq;
                            A(p, k) = A(k, p);

                            A(k, q) = s * akp + c * akq;
                            A(q, k) = A(k, q);
                        }

                        // Update the diagonal entries.
                        A(p, p) =
                            c * c * app
                            - 2.0 * s * c * apq
                            + s * s * aqq;

                        A(q, q) =
                            s * s * app
                            + 2.0 * s * c * apq
                            + c * c * aqq;

                        // The rotation eliminates this off-diagonal pair.
                        A(p, q) = 0.0;
                        A(q, p) = 0.0;

                        // Apply the same rotation to the eigenvectors.
                        for (int k = 0; k < n; ++k)
                        {
                            const double vkp = V(k, p);
                            const double vkq = V(k, q);

                            V(k, p) = c * vkp - s * vkq;
                            V(k, q) = s * vkp + c * vkq;
                        }
                    }
                }

                // Check convergence after the full sweep.
                double largestOffDiagonal = 0.0;
                double finalScale = 0.0;

                for (int i = 0; i < n; ++i)
                {
                    for (int j = 0; j < n; ++j)
                    {
                        finalScale = std::max(
                            finalScale, std::abs(A(i, j))
                        );

                        if (i != j)
                        {
                            largestOffDiagonal = std::max(
                                largestOffDiagonal,
                                std::abs(A(i, j))
                            );
                        }
                    }
                }

                if (finalScale == 0.0 ||
                    largestOffDiagonal <= tolerance * finalScale)
                {
                    return;
                }
            }

            // Report failure instead of returning an unconverged result.
            throw std::runtime_error(
                "Jacobi eigenvalue algorithm did not converge"
            );
    }
    


    /// @brief 
    /// @param matrix A
    /// @return returns a struct of the 3 matrix from svd A = uEV^T (Check docs)
    InverseKin::SVDResult InverseKin::svdMatrix(const Matrix& A)
    {
        const int rows = A.getRows();
        const int cols = A.getColumns();

        if (rows <= 0 || cols <= 0)
        {
            throw std::invalid_argument(
                "SVD requires a non-empty matrix"
            );
        }

        // This implementation supports thin SVD only when rows >= cols.
        if (rows < cols)
        {
            throw std::invalid_argument(
                "SVD requires rows >= columns"
            );
        }

        // Step 1: Form A^T * A.
        //
        // Numerical limitation: forming A^T * A squares the condition
        // number. This method may lose accuracy for ill-conditioned
        // matrices, especially near singular configurations.
        Matrix B = A.transpose() * A;

        // Step 2: Compute the eigenvalues and eigenvectors of A^T * A.
        // jacobiEigen initializes V itself, so no initial allocation
        // of a separate cols-by-cols matrix is necessary.
        Matrix V(cols, cols);
        jacobiEigen(B, V, cols);

        std::vector<double> eigenvalues(cols);

        for (int i = 0; i < cols; i++)
        {
            eigenvalues[i] = B(i, i);

            if (!std::isfinite(eigenvalues[i]))
            {
                throw std::runtime_error(
                    "SVD encountered a non-finite eigenvalue"
                );
            }
        }

        // Step 3: Sort eigenvalues in descending order.
        // Swap the corresponding columns of V at the same time.
        for (int i = 0; i < cols - 1; i++)
        {
            int largest = i;

            for (int j = i + 1; j < cols; j++)
            {
                if (eigenvalues[j] > eigenvalues[largest])
                {
                    largest = j;
                }
            }

            if (largest != i)
            {
                std::swap(eigenvalues[i], eigenvalues[largest]);

                for (int r = 0; r < cols; r++)
                {
                    std::swap(V(r, i), V(r, largest));
                }
            }
        }

        // Step 4: Convert eigenvalues to singular values.
        Matrix S(cols, cols);
        std::vector<double> singularValues(cols, 0.0);

        for (int i = 0; i < cols; i++)
        {
            // Tiny negative eigenvalues can result from rounding.
            singularValues[i] = std::sqrt(
                std::max(0.0, eigenvalues[i])
            );
        }

        // Use a scale-relative numerical-rank threshold.
        const double sigmaMax = singularValues[0];

        const double rankTolerance =
            std::numeric_limits<double>::epsilon()
            * std::max(rows, cols)
            * sigmaMax;

        for (int i = 0; i < cols; i++)
        {
            if (singularValues[i] <= rankTolerance)
            {
                singularValues[i] = 0.0;
            }

            S(i, i) = singularValues[i];
        }

        // Step 5: Calculate the nonzero columns of U using
        // A * V = U * S, so u_j = A*v_j / sigma_j.
        Matrix U(rows, cols);
        Matrix AV = A * V;

        for (int j = 0; j < cols; j++)
        {
            if (singularValues[j] == 0.0)
            {
                continue;
            }

            for (int i = 0; i < rows; i++)
            {
                U(i, j) = AV(i, j) / singularValues[j];
            }
        }

        // Step 6: Complete zero-singular-value columns of U.
        //
        // These columns can be any unit vectors orthogonal to the
        // existing columns. Their singular values are zero, so they
        // do not change the reconstructed matrix.
        for (int j = 0; j < cols; ++j)
        {
            if (singularValues[j] != 0.0)
            {
                continue;
            }

            bool foundBasisVector = false;

            for (int candidate = 0;
                 candidate < rows && !foundBasisVector;
                 ++candidate)
            {
                std::vector<double> u(rows, 0.0);
                u[candidate] = 1.0;

                // Modified Gram-Schmidt, repeated twice to improve
                // orthogonality in floating-point arithmetic.
                for (int pass = 0; pass < 2; pass++)
                {
                    for (int k = 0; k < j; k++)
                    {
                        double dot = 0.0;

                        for (int r = 0; r < rows; r++)
                        {
                            dot += u[r] * U(r, k);
                        }

                        for (int r = 0; r < rows; r++)
                        {
                            u[r] -= dot * U(r, k);
                        }
                    }
                }

                double normSquared = 0.0;

                for (int r = 0; r < rows; r++)
                {
                    normSquared += u[r] * u[r];
                }

                const double norm = std::sqrt(normSquared);

                if (norm > 1e-10)
                {
                    for (int r = 0; r < rows; r++)
                    {
                        U(r, j) = u[r] / norm;
                    }

                    foundBasisVector = true;
                }
            }

            if (!foundBasisVector)
            {
                throw std::runtime_error(
                    "Could not complete the orthonormal basis for U"
                );
            }
        }

        // returns the matrix
        return SVDResult{U, S, V};

    }


    /// @brief 
    /// @param endEffectorPosition the end effector position
    /// @return Returns the jacobian matrix
    Matrix InverseKin::calculateJacobian(
        const Matrix& endEffectorPosition)
    {
        if (jointFrames.size() != NUM_JOINTS)
        {
            throw std::runtime_error(
                "Joint frames must be calculated before the Jacobian."
            );
        }

        Matrix jacobian(6, NUM_JOINTS);

        for (int i = 0; i < NUM_JOINTS; ++i)
        {
            Matrix column = calculateJacobianColumn(
                jointFrames[i],
                endEffectorPosition
            );

            for (int j = 0; j < 6; ++j)
            {
                jacobian(j, i) = column(j, 0);
            }
        }

        return jacobian;
    }


    /// @brief 
    /// @param S 
    /// @return calculates the sigma plus 
    Matrix InverseKin::calcSigmaPlus(const Matrix& S)
    {
        const int rows = S.getRows();
        const int cols = S.getColumns();

        Matrix sigmaInverse = Matrix(rows,cols);

        for(int i = 0; i < rows; i++)
        {
            for(int  j = 0 ; j < cols; j++)
            {
                if(i==j)
                {
                    double val = S(i,j);

                    //Note to self add an epsilon constant
                    if(val >= 0.001)
                    {
                        sigmaInverse(i,j) = (1/val);
                    }

                }
                
            }
        }

        return sigmaInverse;

    }


    /// @brief 
    /// @param V 
    /// @param S 
    /// @param UT 
    /// @return calculates the pseudo inverse
    Matrix InverseKin::calcPseudoInverse(const Matrix& V, const Matrix& S, const Matrix& UT)
    {
        Matrix inverse = V*S;
        inverse = inverse*UT;
        return inverse;
    }





    /// @brief 
    /// @param pseudoInverse the pseudo inverse
    /// @param errorVector the error vector
    /// @return calculates the joint corrections
    std::vector<double> InverseKin::calcJointCorrections(const Matrix& pseudoInverse, const std::vector<double>& errorVector)
    {
        const int rows = pseudoInverse.getRows();
        const int cols = pseudoInverse.getColumns();

        // Check that matrix and vector dimensions are compatible.
        if (cols != static_cast<int>(errorVector.size()))
        {
            throw std::invalid_argument("Incompatible matrix and error vector dimensions");
        }

        std::vector<double> correctionVector(rows, 0.0);

        // Matrix-vector multiplication: deltaQ = J+ * errorVector
        for (int i = 0; i < rows; i++)
        {
            for (int j = 0; j < cols; j++)
            {
                correctionVector[i] += pseudoInverse(i, j) * errorVector[j];
            }
        }

        return correctionVector;
    }


    /// @brief 
    /// @param jointAngles the current joint angles
    /// @return returns the forward kinematics of the system
    Matrix InverseKin::forwardKinematics(
        const std::vector<double>& jointAngles)
    {
        if (jointAngles.size() != NUM_JOINTS)
        {
            throw std::invalid_argument(
                "Forward kinematics requires 6 joint angles."
            );
        }

        Matrix transform = Matrix::identity(4);

        jointFrames.clear();

        for (int i = 0; i < NUM_JOINTS; ++i)
        {
            storeJointFrame(transform);

            Matrix jointTransform = createDHTransform(
                DH_TABLE[i],
                jointAngles[i]
            );

            transform = transform * jointTransform;
        }

        return transform;
    }





    /// @brief 
    /// @param x 
    /// @param y 
    /// @param z 
    /// @return creats a vector 3
    Matrix InverseKin::createVector3(double x, double y, double z)
    {
        Matrix result(3, 1);

        result(0, 0) = x;
        result(1, 0) = y;
        result(2, 0) = z;

        return result;
    }



    /// @brief 
    /// @param a 
    /// @param b 
    /// @return the cross product of matrix a and b 
    Matrix InverseKin::crossProduct(const Matrix& a, const Matrix& b)
    {
        if (a.getRows() != 3 || a.getColumns() != 1 ||
            b.getRows() != 3 || b.getColumns() != 1)
        {
            throw std::invalid_argument(
                "Cross product requires two 3x1 vectors."
            );
        }

        Matrix result(3, 1);

        result(0, 0) =
            a(1, 0) * b(2, 0) -
            a(2, 0) * b(1, 0);

        result(1, 0) =
            a(2, 0) * b(0, 0) -
            a(0, 0) * b(2, 0);

        result(2, 0) =
            a(0, 0) * b(1, 0) -
            a(1, 0) * b(0, 0);

        return result;
    }





    /// @brief creats the dh transform
    /// @param dh transform perameters
    /// @param jointAngle joint angle
    /// @return the dh transform
    Matrix InverseKin::createDHTransform(const DHParameters& dh,double jointAngle)
    {
        // Calculate the joint angle including its offset
        double theta = jointAngle + dh.thetaOffset;

        // Precalculate trigonometric values
        double ct = std::cos(theta);
        double st = std::sin(theta);
        double ca = std::cos(dh.alpha);
        double sa = std::sin(dh.alpha);

        // Create a 4x4 transformation matrix
        Matrix transform(4, 4);

        // First row
        transform(0, 0) = ct;
        transform(0, 1) = -st * ca;
        transform(0, 2) = st * sa;
        transform(0, 3) = dh.a * ct;

        // Second row
        transform(1, 0) = st;
        transform(1, 1) = ct * ca;
        transform(1, 2) = -ct * sa;
        transform(1, 3) = dh.a * st;

        // Third row
        transform(2, 0) = 0.0;
        transform(2, 1) = sa;
        transform(2, 2) = ca;
        transform(2, 3) = dh.d;

        // Fourth row
        transform(3, 0) = 0.0;
        transform(3, 1) = 0.0;
        transform(3, 2) = 0.0;
        transform(3, 3) = 1.0;

        return transform;
    }

    /// @brief finds the position matrix
    /// @param transform matrix
    /// @return returns a matrix of the position
    Matrix InverseKin::extractPosition(const Matrix& transform)
    {
        if (transform.getRows() != 4 ||
            transform.getColumns() != 4)
        {
            throw std::invalid_argument(
                "Transformation matrix must be 4x4."
            );
        }

        return createVector3(
            transform(0, 3),
            transform(1, 3),
            transform(2, 3)
        );
    }

    /// @brief finds the extractrotation matrix
    /// @param transform The transform matrix
    /// @return Returns a matrix of the rotation
    Matrix InverseKin::extractRotation(const Matrix& transform)
    {
        if (transform.getRows() != 4 ||transform.getColumns() != 4)
        {
            throw std::invalid_argument(
                "Transformation matrix must be 4x4."
            );
        }

        Matrix rotation(3, 3);

        for (int i = 0; i < 3; ++i)
        {
            for (int j = 0; j < 3; ++j)
            {
                rotation(i, j) = transform(i, j);
            }
        }

        return rotation;
    }

    /// @brief changes the rpy to rotation
    /// @param rotation the rotation matrix
    /// @return a list of vectors
    std::vector<double> InverseKin::rotationToRPY(const Matrix& rotation)
    {
        if (rotation.getRows() != 3 ||
            rotation.getColumns() != 3)
        {
            throw std::invalid_argument(
                "Rotation matrix must be 3x3."
            );
        }

        double pitch = std::asin(
            std::clamp(-rotation(2, 0), -1.0, 1.0)
        );

        double roll;
        double yaw;

        if (std::abs(std::cos(pitch)) > 1e-8)
        {
            roll = std::atan2(
                rotation(2, 1),
                rotation(2, 2)
            );

            yaw = std::atan2(
                rotation(1, 0),
                rotation(0, 0)
            );
        }
        else
    {
        roll = 0.0;

        yaw = std::atan2(
            -rotation(0, 1),
            rotation(1, 1)
        );
    }

        return {roll, pitch, yaw};
    }

    /// @brief Stores the joint frame
    /// @param transform the transform matrix
    void InverseKin::storeJointFrame(const Matrix& transform)
    {
        JointFrame frame{
            extractPosition(transform),
            createVector3(
                transform(0, 2),
                transform(1, 2),
                transform(2, 2)
            )
        };

        jointFrames.push_back(frame);
    }

    /// @brief Calculates the jacobian column
    /// @param jointFrame the frame of the joints
    /// @param endEffectorPosition The position of the end effect gripper
    /// @return returns a matrix
    Matrix InverseKin::calculateJacobianColumn(
    const JointFrame& jointFrame,
    const Matrix& endEffectorPosition)
    {
        Matrix positionDifference =
        endEffectorPosition - jointFrame.origin;

    Matrix linear = crossProduct(
        jointFrame.axis,
            positionDifference
    );

        Matrix result(6, 1);

        for (int i = 0; i < 3; ++i)
        {
            result(i, 0) = linear(i, 0);
            result(i + 3, 0) = jointFrame.axis(i, 0);
        }

        return result;


    }

    /// @brief  Gets the current joint angles
    /// @return Returns the joint angles
    const std::vector<double>& InverseKin::getJointAngles() const
    {
        return currentJointAngles;
    }



    /// @brief Calculates the positional error 
    /// @param targetPose where we should be
    /// @param currentPose where we are
    /// @return returns a matrix
    Matrix InverseKin::calculatePoseError(
    const Pose& targetPose,
    const Pose& currentPose
)
{
    // Validate position dimensions.
    if (targetPose.position.getRows() != 3 ||
        targetPose.position.getColumns() != 1 ||
        currentPose.position.getRows() != 3 ||
        currentPose.position.getColumns() != 1)
    {
        throw std::invalid_argument(
            "Pose positions must be 3x1 vectors."
        );
    }

    // Validate rotation dimensions.
    if (targetPose.rotation.getRows() != 3 ||
        targetPose.rotation.getColumns() != 3 ||
        currentPose.rotation.getRows() != 3 ||
        currentPose.rotation.getColumns() != 3)
    {
        throw std::invalid_argument(
            "Pose rotations must be 3x3 matrices."
        );
    }

    Matrix error(6, 1);

    for (int i = 0; i < 3; ++i)
    {
        error(i, 0) =
            targetPose.position(i, 0) -
            currentPose.position(i, 0);
    }

    Matrix rotationError =
        targetPose.rotation *
        currentPose.rotation.transpose();

    double trace =
        rotationError(0, 0) +
        rotationError(1, 1) +
        rotationError(2, 2);

    double cosTheta = (trace - 1.0) / 2.0;

    // Clamp to avoid floating-point errors in acos.
    cosTheta = std::clamp(cosTheta, -1.0, 1.0);

    double theta = std::acos(cosTheta);

    Matrix orientationError(3, 1);

    if (theta < 1e-8)
    {
        orientationError(0, 0) =
            0.5 * (
                rotationError(2, 1) -
                rotationError(1, 2)
            );

        orientationError(1, 0) =
            0.5 * (
                rotationError(0, 2) -
                rotationError(2, 0)
            );

        orientationError(2, 0) =
            0.5 * (
                rotationError(1, 0) -
                rotationError(0, 1)
            );
    }

    else if (std::abs(3.14159265358979323846 - theta) < 1e-6)
    {
        double x = std::sqrt(
            std::max(0.0, (rotationError(0, 0) + 1.0) / 2.0)
        );

        double y = std::sqrt(
            std::max(0.0, (rotationError(1, 1) + 1.0) / 2.0)
        );

        double z = std::sqrt(
            std::max(0.0, (rotationError(2, 2) + 1.0) / 2.0)
        );

        // Determine signs using the off-diagonal elements.
        if (rotationError(0, 1) + rotationError(1, 0) < 0.0)
        {
            y = -y;
        }

        if (rotationError(0, 2) + rotationError(2, 0) < 0.0)
        {
            z = -z;
        }

        if (rotationError(1, 2) + rotationError(2, 1) < 0.0)
        {
            // Resolve the sign ambiguity using the largest component.
            if (std::abs(x) >= std::abs(y) &&
                std::abs(x) >= std::abs(z))
            {
                z = (rotationError(0, 2) + rotationError(2, 0))
                    / (4.0 * x);
            }
            else if (std::abs(y) >= std::abs(z))
            {
                z = (rotationError(1, 2) + rotationError(2, 1))
                    / (4.0 * y);
            }
        }

        double norm = std::sqrt(x*x + y*y + z*z);

        if (norm < 1e-12)
        {
            throw std::runtime_error(
                "Could not calculate rotation axis."
            );
        }

        orientationError(0, 0) = theta * x / norm;
        orientationError(1, 0) = theta * y / norm;
        orientationError(2, 0) = theta * z / norm;
    }

    else
    {
        double scale = theta / (2.0 * std::sin(theta));

        orientationError(0, 0) =
            scale * (
                rotationError(2, 1) -
                rotationError(1, 2)
            );

        orientationError(1, 0) =
            scale * (
                rotationError(0, 2) -
                rotationError(2, 0)
            );

        orientationError(2, 0) =
            scale * (
                rotationError(1, 0) -
                rotationError(0, 1)
            );
    }

    for (int i = 0; i < 3; ++i)
    {
        error(i + 3, 0) = orientationError(i, 0);
    }

    return error;
}


/// @brief updates the joint angles 
/// @param corrections 
/// @param alpha 
void InverseKin::updateJointAngles(
    const std::vector<double>& corrections,
    double alpha
)
{
    // Validate correction vector size.
    if (corrections.size() != NUM_JOINTS)
    {
        throw std::invalid_argument(
            "Exactly 6 joint corrections are required."
        );
    }

    // Validate alpha.
    if (!std::isfinite(alpha) || alpha < 0.0 || alpha > 1.0)
    {
        throw std::invalid_argument(
            "Alpha must be between 0 and 1."
        );
    }

    // Update each joint angle.
    for (int i = 0; i < NUM_JOINTS; ++i)
    {
        if (!std::isfinite(corrections[i]))
        {
            throw std::invalid_argument(
                "Joint corrections must be finite."
            );
        }

        currentJointAngles[i] += alpha * corrections[i];
    }
}



    

 

}

    

