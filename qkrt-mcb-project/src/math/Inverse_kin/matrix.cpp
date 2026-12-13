#include "matrix.hpp"
#include <stdexcept>

namespace qkrt
{
    /// @brief Matrix constructor, takes in rows and columns and creates a rxc matrix
    /// @param rows
    /// @param columns
    Matrix::Matrix(int rows, int columns)
    {
        this->rows = rows;
        this->columns = columns;

        for (int r = 0; r < rows; r++)
        {
            std::vector<double> row;

            for (int c = 0; c < columns; c++)
            {
                row.push_back(0.0);
            }

            data.push_back(row);
        }
    }


    /// @brief Inverses the matrix using Gauss-Jordan elimination
    /// @return returns a new inverted matrix
    Matrix Matrix::inverse() const
    {
        
     // An inverse only exists for square matrices
     if (rows != columns)
     {
        throw std::invalid_argument
        (
            "Only square matrices can be inverted"
        );
     }

    // Create an augmented matrix [A | I]
    Matrix augmented(rows, columns * 2);

    // Put the original matrix on the left
    // and the identity matrix on the right
    for (int r = 0; r < rows; r++)
    {
        for (int c = 0; c < columns; c++)
        {
            augmented(r, c) = data[r][c];
        }

        augmented(r, r + columns) = 1.0;
    }

    const double epsilon = 1e-9;

    // Gauss-Jordan elimination
    for (int pivotColumn = 0; pivotColumn < columns; pivotColumn++)
    {
        // Find the row with the largest pivot
        int pivotRow = pivotColumn;

        for (int r = pivotColumn + 1; r < rows; r++)
        {
            if (std::abs(augmented(r, pivotColumn)) >
                std::abs(augmented(pivotRow, pivotColumn)))
            {
                pivotRow = r;
            }
        }

        // If the pivot is too close to zero,
        // the matrix cannot be inverted
        if (std::abs(augmented(pivotRow, pivotColumn)) < epsilon)
        {
            throw std::invalid_argument(
                "Matrix is singular and cannot be inverted"
            );
        }

        // Swap the current row with the pivot row
        if (pivotRow != pivotColumn)
        {
            for (int c = 0; c < columns * 2; c++)
            {
                std::swap(
                    augmented(pivotColumn, c),
                    augmented(pivotRow, c)
                );
            }
        }

        // Divide the pivot row by the pivot
        // so that the pivot becomes 1
        double pivot = augmented(pivotColumn, pivotColumn);

        for (int c = 0; c < columns * 2; c++)
        {
            augmented(pivotColumn, c) /= pivot;
        }

        // Make every other value in this column 0
        for (int r = 0; r < rows; r++)
        {
            if (r == pivotColumn)
            {
                continue;
            }

            double factor = augmented(r, pivotColumn);

            for (int c = 0; c < columns * 2; c++)
            {
                augmented(r, c) -=
                    factor * augmented(pivotColumn, c);
            }
        }
    }


    // Extract the right half of [I | A^-1]
    Matrix result(rows, columns);

    for (int r = 0; r < rows; r++)
    {
        for (int c = 0; c < columns; c++)
        {
            result(r, c) = augmented(r, c + columns);
        }
    }

        return result;
    }



    /// @brief Transposes the matrix aka A^T
    /// @return returns a new matrix that has been transposed
    Matrix Matrix::transpose() const
    {
        Matrix t_matrix(columns, rows);

        for (int r = 0; r < rows; r++)
        {
            for (int c = 0; c < columns; c++)
            {
                t_matrix(c, r) = data[r][c];
            }
        }
        return t_matrix;
    }


    /// @brief Adds another matrix to this matrix
    /// @param other matrix to add
    /// @return the combined matrix
    Matrix Matrix::operator+(const Matrix& other) const
    {
        if (rows != other.rows || columns != other.columns)
        {
            throw std::invalid_argument("Matrix dimensions must match");
        }

        Matrix result(rows, columns);

        for (int r = 0; r < rows; r++)
        {
            for (int c = 0; c < columns; c++)
            {
                result(r, c) = data[r][c] + other.data[r][c];
            }
        }

        return result;
    }

    /// @brief Matrix multiplication
    /// @param other matrix to multiply
    /// @return the multiplied matrix
    Matrix Matrix::operator*(const Matrix& other) const
    {
        if (columns != other.rows) 
        { 
            throw std::invalid_argument( "Incompatible dimensions for matrix multiplication" ); 
        }

        Matrix result(rows, other.columns); 
        for (int i = 0; i < rows; i++) 
        { 
            for (int j = 0; j < other.columns; j++) 
            { 
                for (int k = 0; k < columns; k++) 
                { 
                    result(i, j) += data[i][k] * other.data[k][j]; 
                } 
            } 
        } 
        return result;
    }


    /// @brief Returns the identity matrix of the size specified
    /// @param size of the matrix
    /// @return the identity matrix
    Matrix Matrix::identity(int size)
    {
        Matrix iden(size,size);

        for (int r = 0; r < size; r++)
        {
            iden(r,r) = 1;
        }

        return iden;
    }

    /// @brief Subtracts another matrix from this matrix
    /// @param other matrix to subtract
    /// @return the subtracted matrix
    Matrix Matrix::operator-(const Matrix& other) const
    {
        if (rows != other.rows || columns != other.columns)
        {
            throw std::invalid_argument("Matrix dimensions must match");
        }

        Matrix result(rows, columns);

        for (int r = 0; r < rows; r++)
        {
            for (int c = 0; c < columns; c++)
            {
                result(r, c) = data[r][c] - other.data[r][c];
            }
        }

        return result;
    }


    // Edits the matrix element at the position
    double& Matrix::operator()(int row, int column)
    {
        return data[row][column];
    }


    // Returns the matrix element at the position
    double Matrix::operator()(int row, int column) const
    {
        return data[row][column];
    }
}
