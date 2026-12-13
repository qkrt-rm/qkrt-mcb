# Inverse Kinematics (IK) Library Documentation

## Overview

This library provides the mathematical tools required to calculate the joint angles of a six-degree-of-freedom (6-DOF) robotic arm to reach a desired end-effector position and orientation.

The library uses numerical inverse kinematics, which iteratively adjusts joint angles until the end-effector reaches the requested pose within a specified tolerance.

The implementation is separated into two main components:

- **Matrix Class:** Provides matrix operations required for linear algebra, transformations, and numerical calculations.
- **InverseKin Class:** Implements forward kinematics, inverse kinematics, Jacobian calculations, and Singular Value Decomposition (SVD).

The library is designed to calculate joint angles independently of the robot's hardware. It does not directly control motors or communicate with hardware. The returned joint angles can be passed to a separate hardware-control layer.

---

# Table of Contents

1. [Matrix Class](#matrix-class)
2. [Singular Value Decomposition (SVD)](#singular-value-decomposition-svd)
3. [Inverse Kinematics](#inverse-kinematics)
4. [Forward Kinematics](#forward-kinematics)
5. [Denavit-Hartenberg Parameters](#denavit-hartenberg-parameters)
6. [Pose Error](#pose-error)
7. [Jacobian Matrix](#jacobian-matrix)
8. [Jacobian Pseudoinverse](#jacobian-pseudoinverse)
9. [Joint Angle Updates](#joint-angle-updates)
10. [Solver Implementation](#solver-implementation)
11. [Usage Example](#usage-example)
12. [Configuration and Numerical Considerations](#configuration-and-numerical-considerations)
13. [Limitations](#limitations)

---

# Matrix Class

## What Is a Matrix?

A matrix is a rectangular array of numbers arranged in rows and columns.

Matrices are used throughout the IK library to represent and manipulate mathematical transformations and relationships between the robot's joints, positions, and orientations.

They provide a convenient way to perform operations such as transforming coordinates, solving systems of equations, and calculating inverse transformations.

For more information about the mathematics behind matrices and linear algebra, see the following playlist:

[3Blue1Brown — Essence of Linear Algebra](https://www.youtube.com/playlist?list=PLZHQObOWTQDPD3MizzM2xVFitgF8hE_ab)

Credit: **3Blue1Brown**

## Matrix Addition

Matrix addition is performed by adding the elements at the same row and column positions.

For example:

$$
A =
\begin{bmatrix}
4 & 5 \\
7 & 8
\end{bmatrix}
$$

$$
B =
\begin{bmatrix}
1 & 3 \\
2 & 4
\end{bmatrix}
$$

The addition is:

$$
A+B =
\begin{bmatrix}
4+1 & 5+3 \\
7+2 & 8+4
\end{bmatrix}
=
\begin{bmatrix}
5 & 8 \\
9 & 12
\end{bmatrix}
$$

Both matrices must have the same dimensions.

In the Matrix class:

```cpp
Matrix result = A + B;
```

## Matrix Subtraction

Matrix subtraction is performed by subtracting corresponding elements.

For example:

$$
A =
\begin{bmatrix}
5 & 6 \\
9 & 3
\end{bmatrix}
$$

$$
B =
\begin{bmatrix}
1 & 2 \\
4 & 5
\end{bmatrix}
$$

$$
A-B =
\begin{bmatrix}
5-1 & 6-2 \\
9-4 & 3-5
\end{bmatrix}
=
\begin{bmatrix}
4 & 4 \\
5 & -2
\end{bmatrix}
$$

Both matrices must have the same dimensions.

In the Matrix class:

```cpp
Matrix result = A - B;
```

## Matrix Inverse

The inverse of a matrix is a matrix that, when multiplied by the original matrix, produces the identity matrix.

For a matrix A, its inverse is written as A^-1:

$$
AA^{-1}=I
$$

For example:

$$
A =
\begin{bmatrix}
1 & 2 \\
3 & 4
\end{bmatrix}
$$

Its inverse is:

$$
A^{-1} =
\begin{bmatrix}
-2 & 1 \\
1.5 & -0.5
\end{bmatrix}
$$

Therefore:

$$
AA^{-1} =
\begin{bmatrix}
1 & 0 \\
0 & 1
\end{bmatrix}
=I
$$

The Matrix class calculates inverses using **Gauss-Jordan elimination**.

The original matrix is combined with an identity matrix to create an augmented matrix:

$$
[A \mid I]
$$

Row operations are performed until the left side becomes the identity matrix:

$$
[I \mid A^{-1}]
$$

The right side is then extracted as the inverse.

Only square matrices can have an inverse. Additionally, some square matrices are singular, meaning they do not have an inverse.

In the Matrix class:

```cpp
Matrix inverse = A.inverse();
```

## Matrix Transpose

The transpose of a matrix switches its rows and columns.

For example:

$$
A =
\begin{bmatrix}
1 & 2 & 3 \\
4 & 5 & 6
\end{bmatrix}
$$

Its transpose is:

$$
A^T =
\begin{bmatrix}
1 & 4 \\
2 & 5 \\
3 & 6
\end{bmatrix}
$$

An element at row r and column c becomes the element at row c and column r.

A matrix with dimensions m x n becomes an n x m matrix after transposition.

In the Matrix class:

```cpp
Matrix transposed = A.transpose();
```

## Matrix Multiplication

Matrix multiplication combines two matrices by taking the dot product of each row of the first matrix with each column of the second matrix.

For example:

$$
A =
\begin{bmatrix}
1 & 2 \\
3 & 4
\end{bmatrix}
$$

$$
B =
\begin{bmatrix}
5 & 6 \\
7 & 8
\end{bmatrix}
$$

$$
AB =
\begin{bmatrix}
(1)(5)+(2)(7) & (1)(6)+(2)(8) \\
(3)(5)+(4)(7) & (3)(6)+(4)(8)
\end{bmatrix}
$$

$$
AB =
\begin{bmatrix}
19 & 22 \\
43 & 50
\end{bmatrix}
$$

For multiplication to be possible, the number of columns in the first matrix must equal the number of rows in the second matrix.

For example:

$$
A_{2 \times 3}B_{3 \times 2}=C_{2 \times 2}
$$

In the Matrix class:

```cpp
Matrix result = A * B;
```

## Identity Matrix

The identity matrix is a square matrix where all elements on the main diagonal are 1 and all other elements are 0.

For example, a 3 x 3 identity matrix is:

$$
I =
\begin{bmatrix}
1 & 0 & 0 \\
0 & 1 & 0 \\
0 & 0 & 1
\end{bmatrix}
$$

The identity matrix behaves like the number 1 in normal multiplication:

$$
AI=IA=A
$$

It is particularly important when calculating matrix inverses.

The Matrix class provides a static function for creating an identity matrix:

```cpp
Matrix identity = Matrix::identity(3);
```

---

# Singular Value Decomposition (SVD)

## Mathematical Background

Singular Value Decomposition (SVD) is a mathematical technique that decomposes a matrix into three matrices:

$$
A=U\Sigma V^T
$$

For an input matrix A with dimensions m x n, where m >= n, the implementation returns:

| Matrix | Dimensions | Description |
|---|---|---|
| U | m x n | Left singular vectors |
| S | n x n | Diagonal matrix of singular values |
| V | n x n | Right singular vectors |
| V^T | n x n | Transpose of the right singular vectors |

The singular values are non-negative and sorted in descending order.

They indicate how strongly a matrix acts along its corresponding singular-vector directions.

### Why Is SVD Used in Inverse Kinematics?

The Jacobian matrix describes how changes in joint angles affect the end-effector's position and orientation.

However, certain robot configurations can cause the Jacobian to become singular or nearly singular.

In these configurations, some directions of movement become difficult or impossible to achieve.

SVD helps identify these directions by examining the singular values.

- Large singular values indicate directions with relatively strong influence.
- Small singular values indicate directions with weak influence.
- Zero singular values indicate directions in which the Jacobian has no influence.

SVD is used to calculate the Jacobian pseudoinverse, allowing the solver to calculate joint corrections even when the Jacobian cannot be conventionally inverted.

## Jacobi Eigenvalue Algorithm

### Purpose

`jacobiEigen()` is an internal helper function that calculates the eigenvalues and eigenvectors of a real, symmetric square matrix using the Jacobi eigenvalue algorithm.

It is used by `svdMatrix()` to diagonalize A^T A.

The algorithm repeatedly applies rotations to reduce the off-diagonal entries of a matrix until it becomes approximately diagonal.

### Function Declaration

```cpp
static void jacobiEigen(
    Matrix& A,
    Matrix& V,
    int n
);
```

### Parameters

| Parameter | Description |
|---|---|
| `A` | The symmetric matrix being diagonalized. Modified in place. |
| `V` | Stores the eigenvectors as columns. Initialized to the identity matrix. |
| `n` | Dimension of the square matrix. |

### Algorithm

**Step 1: Initialize the Eigenvector Matrix**

The eigenvector matrix starts as the identity matrix:

$$
V=I
$$

Every Jacobi rotation is also applied to V, accumulating the rotations required to construct the eigenvectors.

**Step 2: Find Off-Diagonal Entries**

The algorithm searches for off-diagonal entries that need to be reduced.

It calculates the maximum absolute matrix entry to establish the scale of the matrix.

If the matrix is entirely zero, it is already diagonal and the function returns.

A scale-dependent threshold is used to skip entries that are already sufficiently small:

$$
\text{skipTolerance}=10(10^{-12})(\text{scale})
$$

**Step 3: Calculate a Jacobi Rotation**

For a selected pair of indices p and q, the algorithm uses:

- a_pp: Diagonal entry at p.
- a_qq: Diagonal entry at q.
- a_pq: Selected off-diagonal entry.

The rotation angle is:

$$
\theta =
\frac{1}{2}
\operatorname{atan2}(2a_{pq},a_{qq}-a_{pp})
$$

The sine and cosine of this angle determine the rotation:

$$
c=\cos(\theta)
$$

$$
s=\sin(\theta)
$$

The rotation updates the selected rows and columns while preserving symmetry.

The same rotation is applied to the eigenvector matrix V.

**Step 4: Check Convergence**

After each complete sweep, the algorithm calculates the largest remaining off-diagonal entry.

Convergence is achieved when:

$$
\text{largestOffDiagonal}
\leq
10^{-12}\cdot\text{finalScale}
$$

The implementation uses:

- Maximum of 100 sweeps.
- Convergence tolerance of 10^-12.
- Skip tolerance of 10^-11 multiplied by the matrix scale.

If the algorithm does not converge within 100 sweeps, it throws a `std::runtime_error`.

### Result

After successful convergence:

- The diagonal entries of A approximate the eigenvalues.
- The columns of V contain the corresponding eigenvectors.
- The modified matrix A is approximately diagonal.

The mathematical result is:

$$
A_{\text{original}}\approx VDV^T
$$

where D contains the eigenvalues along its main diagonal.

The function modifies both matrices passed by reference.

## SVD Implementation

### Purpose

`InverseKin::svdMatrix()` calculates the singular value decomposition of an input matrix.

It uses the relationship between singular values and the eigenvalues of A^T A.

### Function Declaration

```cpp
InverseKin::SVDResult InverseKin::svdMatrix(
    const Matrix& A
);
```

### Return Structure

The function returns an `SVDResult` containing:

```cpp
struct SVDResult
{
    Matrix U;
    Matrix S;
    Matrix V;
};
```

The decomposition can be reconstructed using:

$$
A\approx USV^T
$$

### Input Requirements

The input matrix must:

- Have at least one row.
- Have at least one column.
- Have at least as many rows as columns: m >= n.

Empty matrices and matrices where m < n are rejected using `std::invalid_argument`.

### Algorithm

**Step 1: Calculate A^T A**

The function calculates:

$$
B=A^TA
$$

For an input matrix with dimensions m x n:

$$
A^T_{n\times m}A_{m\times n}=B_{n\times n}
$$

The resulting matrix is symmetric.

This allows the implementation to use the Jacobi eigenvalue algorithm.

**Step 2: Calculate Eigenvalues and Eigenvectors**

The function passes B to `jacobiEigen()`.

After convergence:

- The diagonal entries of B contain the approximate eigenvalues.
- The columns of V contain their corresponding eigenvectors.

These eigenvectors become the right singular vectors of the original matrix.

**Step 3: Sort the Eigenvalues**

The eigenvalues are sorted in descending order.

Whenever two eigenvalues are swapped, their corresponding columns in V are swapped as well.

This ensures that each eigenvector remains associated with its correct eigenvalue.

**Step 4: Calculate the Singular Values**

The singular values are calculated by taking the square root of the eigenvalues:

$$
\sigma_i=\sqrt{\lambda_i}
$$

Where:

- sigma_i is the singular value.
- lambda_i is the corresponding eigenvalue of A^T A.

Small negative eigenvalues caused by floating-point rounding are clamped to zero.

The singular values are then checked against a numerical rank threshold:

$$
\tau=
\epsilon\cdot\max(m,n)\cdot\sigma_{\max}
$$

Where:

- epsilon is the machine precision for `double`.
- m and n are the matrix dimensions.
- sigma_max is the largest singular value.

Values below this threshold are treated as zero.

The singular values are stored along the diagonal of S.

**Step 5: Calculate the Left Singular Vectors**

The singular vectors satisfy:

$$
AV=US
$$

For a nonzero singular value:

$$
u_i=\frac{Av_i}{\sigma_i}
$$

Where:

- v_i is column i of V.
- sigma_i is the corresponding singular value.
- u_i becomes column i of U.

This calculates the left singular vectors.

**Step 6: Handle Zero Singular Values**

When a singular value is zero, the previous equation cannot be used because division by zero is undefined.

Instead, the implementation uses Gram-Schmidt orthogonalization to construct an orthonormal column for U.

The algorithm:

1. Tries standard basis vectors as candidates.
2. Removes components in the directions of previously constructed columns.
3. Repeats orthogonalization twice to improve numerical stability.
4. Calculates the remaining vector's magnitude.
5. Normalizes the vector if its magnitude is sufficiently large.
6. Stores the resulting vector as a column of U.

This allows the function to return a complete set of columns even when the input matrix is rank-deficient.

**Step 7: Return the Result**

The function returns:

```cpp
return SVDResult{U, S, V};
```

The original input matrix is not modified.

### Example Usage

```cpp
Matrix A(3, 2);

// Populate A with values.

InverseKin ik;
InverseKin::SVDResult result = ik.svdMatrix(A);

Matrix U = result.U;
Matrix S = result.S;
Matrix V = result.V;

// Reconstruct the original matrix.
Matrix reconstructed = U * S * V.transpose();
```

The reconstructed matrix should approximately equal the original matrix.

---

# Inverse Kinematics

## Mathematical Background

Inverse kinematics (IK) is the process of determining the joint angles required to position a robot's end-effector at a desired location and orientation.

For a robotic arm, the relationship between joint angles and the end-effector pose is described by forward kinematics:

$$
T=f(q)
$$

Where:

- T is the end-effector transformation.
- q is the vector of joint angles.
- f represents the forward kinematics calculation.

Inverse kinematics attempts to solve:

$$
q=f^{-1}(T)
$$

However, the inverse of the forward kinematics function is generally difficult to calculate directly because the equations are nonlinear.

This library uses an iterative numerical approach based on the Jacobian pseudoinverse.

The solver repeatedly:

1. Calculates the current end-effector pose.
2. Calculates the difference between the current and target poses.
3. Calculates the Jacobian.
4. Computes the Jacobian pseudoinverse using SVD.
5. Calculates joint angle corrections.
6. Updates the joint angles.
7. Repeats until the target is reached or the maximum iteration count is exceeded.

## Robot Configuration

The implementation supports six joints.

The joint angle vector is represented as:

$$
q=
\begin{bmatrix}
q_1\\
q_2\\
q_3\\
q_4\\
q_5\\
q_6
\end{bmatrix}
$$

Each joint angle is stored in radians.

The Denavit-Hartenberg parameters are stored in the `DH_TABLE` and define the robot's geometric configuration.

The solver is independent of the hardware implementation.

---

# Forward Kinematics

## Purpose

Forward kinematics calculates the end-effector's position and orientation using the current joint angles.

It is required by inverse kinematics because the solver needs to know the robot's current pose before calculating how to move toward the target.

The implementation uses homogeneous transformation matrices and Denavit-Hartenberg parameters.

### Function Declaration

```cpp
Matrix forwardKinematics(
    const std::vector<double>& jointAngles
);
```

### Homogeneous Transformation Matrices

A homogeneous transformation matrix combines rotation and translation into a single 4 x 4 matrix:

$$
T=
\begin{bmatrix}
R_{3\times3} & p_{3\times1}\\
0 & 0 & 0 & 1
\end{bmatrix}
$$

Where:

- R represents the rotation.
- p represents the position.

This allows multiple transformations to be combined through matrix multiplication.

### Algorithm

The forward kinematics function:

1. Validates that exactly six joint angles are provided.
2. Initializes the transformation matrix as a 4 x 4 identity matrix.
3. Clears the previously stored joint frames.
4. Stores the current joint frame.
5. Calculates the transformation associated with the current joint.
6. Multiplies the accumulated transformation by the joint transformation.
7. Repeats for all six joints.
8. Returns the final transformation matrix.

The overall transformation is:

$$
T_0^6=T_0^1T_1^2T_2^3T_3^4T_4^5T_5^6
$$

The resulting matrix describes the end-effector relative to the base frame.

---

# Denavit-Hartenberg Parameters

## Purpose

The Denavit-Hartenberg (DH) convention is a method of representing the geometric relationship between consecutive robotic joints.

Each joint is described using four parameters:

| Parameter | Description |
|---|---|
| a | Link length |
| alpha | Link twist |
| d | Link offset |
| theta | Joint angle |

The implementation also supports a joint angle offset:

$$
\theta=\text{jointAngle}+\text{thetaOffset}
$$

### DH Transformation Matrix

The implementation uses the standard DH transformation:

$$
T_i^{i+1}=
\begin{bmatrix}
\cos\theta & -\sin\theta\cos\alpha & \sin\theta\sin\alpha & a\cos\theta\\
\sin\theta & \cos\theta\cos\alpha & -\cos\theta\sin\alpha & a\sin\theta\\
0 & \sin\alpha & \cos\alpha & d\\
0 & 0 & 0 & 1
\end{bmatrix}
$$

Each transformation describes the relationship between two consecutive joint frames.

### Implementation

```cpp
Matrix createDHTransform(
    const DHParameters& dh,
    double jointAngle
);
```

The function:

1. Calculates the joint angle including its offset.
2. Calculates the required sine and cosine values.
3. Constructs the 4 x 4 transformation matrix.
4. Returns the resulting transformation.

The DH table must be populated with the actual robot dimensions and joint configurations before the solver can produce meaningful physical results.

---

# Pose Error

## Purpose

The pose error measures the difference between the robot's current end-effector pose and the desired target pose.

The error is represented as a 6 x 1 vector:

$$
e=
\begin{bmatrix}
e_x\\
e_y\\
e_z\\
e_{rx}\\
e_{ry}\\
e_{rz}
\end{bmatrix}
$$

The first three elements represent positional error, while the last three represent orientation error.

### Position Error

The positional error is calculated by subtracting the current position from the target position:

$$
e_p=p_{\text{target}}-p_{\text{current}}
$$

For example, if:

$$
p_{\text{target}}=
\begin{bmatrix}
5\\
4\\
3
\end{bmatrix}
$$

and:

$$
p_{\text{current}}=
\begin{bmatrix}
2\\
1\\
1
\end{bmatrix}
$$

then:

$$
e_p=
\begin{bmatrix}
3\\
3\\
2
\end{bmatrix}
$$

This gives the direction and magnitude of the required positional correction.

### Orientation Error

Orientation error is calculated using rotation matrices rather than directly subtracting Euler angles.

The relative rotation is:

$$
R_e=R_{\text{target}}R_{\text{current}}^T
$$

The angle of rotation is calculated using the trace:

$$
\theta=
\cos^{-1}
\left(
\frac{\operatorname{trace}(R_e)-1}{2}
\right)
$$

The resulting rotation matrix is converted into an axis-angle error vector.

For most rotation angles:

$$
e_R=
\frac{\theta}{2\sin\theta}
\begin{bmatrix}
R_e(3,2)-R_e(2,3)\\
R_e(1,3)-R_e(3,1)\\
R_e(2,1)-R_e(1,2)
\end{bmatrix}
$$

This represents the required rotational correction.

Special cases are handled when the rotation angle is approximately zero or approximately pi, preventing numerical instability when calculating the rotation axis.

### Combined Pose Error

The position and orientation errors are combined:

$$
e=
\begin{bmatrix}
e_p\\
e_R
\end{bmatrix}
$$

The resulting vector is used by the inverse kinematics solver to determine the required joint corrections.

---

# Jacobian Matrix

## Purpose

The Jacobian describes how small changes in joint angles affect the end-effector's position and orientation.

It establishes the relationship between joint velocities and end-effector velocities:

$$
\dot{x}=J(q)\dot{q}
$$

Where:

- x-dot is the end-effector velocity.
- J(q) is the Jacobian matrix.
- q-dot is the vector of joint velocities.

For a six-joint robotic arm, the Jacobian is a 6 x 6 matrix:

$$
J=
\begin{bmatrix}
J_{11}&J_{12}&\cdots&J_{16}\\
J_{21}&J_{22}&\cdots&J_{26}\\
J_{31}&J_{32}&\cdots&J_{36}\\
J_{41}&J_{42}&\cdots&J_{46}\\
J_{51}&J_{52}&\cdots&J_{56}\\
J_{61}&J_{62}&\cdots&J_{66}
\end{bmatrix}
$$

The first three rows represent linear velocity, while the final three rows represent angular velocity.

## Jacobian Calculation

For a revolute joint, the Jacobian column is calculated using the joint's axis and its position relative to the end-effector.

The linear component is:

$$
J_{v_i}=z_i\times(p_e-o_i)
$$

The angular component is:

$$
J_{\omega_i}=z_i
$$

Where:

- z_i is the joint's rotation axis.
- p_e is the end-effector position.
- o_i is the joint origin.
- The cross symbol represents the cross product.

The complete Jacobian column is:

$$
J_i=
\begin{bmatrix}
z_i\times(p_e-o_i)\\
z_i
\end{bmatrix}
$$

The columns are calculated individually and combined into the final Jacobian matrix.

### Joint Frames

During forward kinematics, the library stores the origin and rotation axis of every joint.

These values are used to calculate the Jacobian without needing to recalculate the individual joint transformations.

The stored joint frame contains:

- Joint origin.
- Joint rotation axis.

### Cross Product

The cross product is used to calculate the linear component of each Jacobian column.

For two vectors:

$$
a=
\begin{bmatrix}
a_x\\
a_y\\
a_z
\end{bmatrix}
\quad
b=
\begin{bmatrix}
b_x\\
b_y\\
b_z
\end{bmatrix}
$$

Their cross product is:

$$
a\times b=
\begin{bmatrix}
a_yb_z-a_zb_y\\
a_zb_x-a_xb_z\\
a_xb_y-a_yb_x
\end{bmatrix}
$$

In the library:

```cpp
Matrix result = crossProduct(a, b);
```

---

# Jacobian Pseudoinverse

## Purpose

The Jacobian pseudoinverse converts the desired end-effector correction into joint angle corrections.

For a nonsingular square Jacobian, the inverse could theoretically be calculated using:

$$
J^{-1}
$$

However, the Jacobian may become singular or nearly singular depending on the robot's configuration.

The library therefore calculates the Moore-Penrose pseudoinverse using SVD.

### SVD Decomposition

The Jacobian is decomposed as:

$$
J=U\Sigma V^T
$$

The pseudoinverse is:

$$
J^+=V\Sigma^+U^T
$$

Where Sigma-plus is the inverse singular value matrix.

### Calculating the Inverse Singular Value Matrix

The inverse singular value matrix is constructed by taking the reciprocal of sufficiently large singular values:

$$
\Sigma^+_{ii}=
\begin{cases}
\frac{1}{\sigma_i}, & \sigma_i\geq0.001\\
0, & \sigma_i<0.001
\end{cases}
$$

This prevents division by extremely small singular values.

Small singular values are treated as zero because attempting to invert them can produce extremely large joint corrections.

The implementation uses a fixed threshold of `0.001`.

### Calculating the Pseudoinverse

The pseudoinverse is constructed through matrix multiplication:

```cpp
Matrix inverse = V * sigmaPlus;
inverse = inverse * UT;
```

Mathematically:

$$
J^+=V\Sigma^+U^T
$$

### Calculating Joint Corrections

Once the pseudoinverse is available, the joint corrections are calculated:

$$
\Delta q=J^+e
$$

Where:

- J-plus is the Jacobian pseudoinverse.
- e is the six-dimensional pose error.
- Delta-q is the vector of joint angle corrections.

The result contains one correction for each of the six joints.

---

# Joint Angle Updates

## Purpose

The joint angle updates apply the calculated corrections to the current joint configuration.

The implementation uses a scaling factor called alpha:

$$
q_{\text{new}}=q_{\text{old}}+\alpha\Delta q
$$

Where:

- q_old represents the current joint angles.
- Delta-q represents the calculated corrections.
- alpha controls the size of each update.

The implementation currently uses:

$$
\alpha=0.5
$$

This means that only half of the calculated correction is applied during each iteration.

Using a smaller alpha can produce more gradual updates, while a larger alpha can produce faster convergence but may cause overshooting.

The update function validates that:

- Exactly six corrections are supplied.
- Alpha is finite and between 0 and 1.
- All joint corrections are finite.

---

# Solver Implementation

## `InverseKin::solve()`

The `solve()` function is the main entry point for inverse kinematics.

### Function Declaration

```cpp
std::vector<double> solve(
    double x,
    double y,
    double z,
    double roll,
    double pitch,
    double yaw
);
```

### Parameters

| Parameter | Description |
|---|---|
| x | Target X position |
| y | Target Y position |
| z | Target Z position |
| roll | Target roll angle |
| pitch | Target pitch angle |
| yaw | Target yaw angle |

Position values use the robot's configured length units. Orientation values are supplied in radians.

### Target Rotation Matrix

The target orientation is constructed using ZYX Euler angles:

$$
R=R_z(yaw)R_y(pitch)R_x(roll)
$$

The resulting matrix describes the desired end-effector orientation.

### Iterative Algorithm

The solver uses the following process:

**Step 1: Validate the Target Pose**

All target position and orientation values are checked to ensure they are finite.

**Step 2: Construct the Target Rotation**

The roll, pitch, and yaw values are converted into a 3 x 3 rotation matrix.

**Step 3: Construct the Target Pose**

The target position and rotation are combined into a Pose object.

**Step 4: Calculate Forward Kinematics**

The current joint angles are used to calculate the current end-effector transformation.

**Step 5: Extract the Current Pose**

The position and orientation are extracted from the transformation matrix.

**Step 6: Calculate the Pose Error**

The difference between the target pose and current pose is calculated.

**Step 7: Check Convergence**

The positional and orientation errors are calculated separately:

$$
e_p=\sqrt{e_x^2+e_y^2+e_z^2}
$$

$$
e_R=\sqrt{e_{rx}^2+e_{ry}^2+e_{rz}^2}
$$

The solver considers the target reached when:

$$
e_p<10^{-4}
$$

and:

$$
e_R<10^{-3}
$$

If both conditions are satisfied, the current joint angles are returned.

**Step 8: Calculate the Jacobian**

The Jacobian is calculated using the current joint frames and end-effector position.

**Step 9: Calculate the SVD**

The Jacobian is decomposed:

$$
J=U\Sigma V^T
$$

**Step 10: Calculate the Inverse Singular Value Matrix**

The singular values are inverted when they are greater than or equal to the configured threshold.

**Step 11: Calculate the Jacobian Pseudoinverse**

The pseudoinverse is calculated:

$$
J^+=V\Sigma^+U^T
$$

**Step 12: Convert the Error to a Vector**

The 6 x 1 pose error matrix is converted into a vector.

**Step 13: Calculate Joint Corrections**

The corrections are calculated:

$$
\Delta q=J^+e
$$

**Step 14: Update Joint Angles**

The corrections are applied using alpha:

$$
q_{\text{new}}=q_{\text{old}}+\alpha\Delta q
$$

**Step 15: Repeat**

The process repeats until the target is reached or the maximum iteration count is exceeded.

If the solver cannot converge, it throws a `std::runtime_error`.

---

# Usage Example

The following example demonstrates how to initialize the inverse kinematics solver and calculate the joint angles required to reach a target pose.

```cpp
#include "inverse_kin.hpp"

#include <iostream>
#include <vector>

int main()
{
    // Initial joint configuration (radians).
    std::vector<double> initialAngles = {
        0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    };

    // Initialize the inverse kinematics solver.
    qkrt::InverseKin ik(initialAngles);

    try
    {
        // Calculate the required joint angles.
        std::vector<double> result = ik.solve(
            0.3,  // X
            0.2,  // Y
            0.4,  // Z
            0.0,  // Roll
            0.0,  // Pitch
            0.0   // Yaw
        );

        // Display the resulting joint angles.
        for (int i = 0; i < result.size(); ++i)
        {
            std::cout << "Joint " << i + 1
                      << ": " << result[i] << " radians\n";
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << "IK Error: " << e.what() << '\n';
    }

    return 0;
}
```

**Important:** The DH parameters must be configured with the actual robot geometry before attempting to solve for meaningful physical joint angles.

---

# Configuration and Numerical Considerations

The inverse kinematics solver uses several constants to control its behaviour.

| Constant | Current Value | Purpose |
|---|---:|---|
| `NUM_JOINTS` | 6 | Number of robot joints |
| `MAX_ITERS` | 100 | Maximum number of solver iterations |
| `TOLERANCE` | 10^-6 | General solver tolerance constant |
| `ALPHA` | 0.5 | Joint update scaling factor |
| Position threshold | 10^-4 | Maximum accepted position error |
| Orientation threshold | 10^-3 | Maximum accepted orientation error |
| SVD rank tolerance | Machine epsilon x dimension x maximum singular value | Identifies numerically negligible singular values |
| Pseudoinverse threshold | 0.001 | Minimum singular value to invert |
| Jacobi tolerance | 10^-12 | Eigenvalue convergence tolerance |
| Jacobi maximum sweeps | 100 | Maximum eigenvalue iterations |

## Numerical Stability

Floating-point calculations can introduce small numerical errors.

The library includes several measures to reduce their effects:

- Clamping values before calculating inverse trigonometric functions.
- Checking for non-finite inputs and intermediate eigenvalues.
- Avoiding division by sufficiently small singular values.
- Using scale-relative thresholds in the Jacobi eigenvalue algorithm.
- Using Gram-Schmidt orthogonalization when constructing missing singular vectors.
- Checking convergence rather than assuming that iterative calculations always succeed.

## Singular Configurations

A robot is in a singular configuration when its Jacobian loses rank.

At these configurations, one or more directions of end-effector movement cannot be independently controlled through joint movement.

SVD helps identify these configurations through small singular values.

The pseudoinverse threshold prevents extremely small singular values from producing excessively large joint corrections.

However, this does not completely eliminate the numerical difficulties associated with singularities.

---

# Limitations

The current implementation has several limitations that should be considered before using it on physical hardware.

### Robot Geometry

The DH table must contain the actual robot dimensions and joint configurations. Placeholder values will not produce meaningful physical results.

### Matrix Dimensions

The SVD implementation supports non-empty matrices where the number of rows is greater than or equal to the number of columns.

### Numerical Conditioning

The SVD implementation calculates A^T A, which squares the condition number:

$$
\kappa(A^TA)=\kappa(A)^2
$$

This can reduce numerical accuracy for ill-conditioned matrices, particularly near singular configurations.

### Joint Limits

The current solver does not enforce physical joint limits. Joint angle corrections are applied directly to the current configuration.

### Collision Detection

The solver does not check whether the robot's arm collides with itself or its surrounding environment.

### Convergence

The iterative solver can fail to reach the target within the maximum number of iterations.

The target may also be outside the robot's reachable workspace.

### Hardware Control

The library only calculates joint angles. It does not control motors, calculate motor velocities, or communicate with the robotic arm.

A separate hardware-control layer is responsible for converting the calculated joint angles into physical motor commands.

---

# Summary

The IK library combines matrix operations, forward kinematics, Jacobian calculations, and Singular Value Decomposition to solve the inverse kinematics problem for a six-joint robotic arm.

The overall process is:

1. **Forward Kinematics:** Calculate the current end-effector pose from the joint angles.
2. **Pose Error:** Determine the difference between the current and target poses.
3. **Jacobian:** Calculate how each joint affects the end-effector's movement.
4. **SVD:** Decompose the Jacobian to identify its singular values and vectors.
5. **Pseudoinverse:** Calculate the Jacobian pseudoinverse using the SVD results.
6. **Joint Corrections:** Calculate the required changes to the joint angles.
7. **Update:** Apply a scaled correction and repeat until convergence.

The result is a modular mathematical library that separates inverse kinematics calculations from the robot's physical hardware implementation.