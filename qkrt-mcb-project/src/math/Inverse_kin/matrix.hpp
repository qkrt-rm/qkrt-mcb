#pragma once

#include <algorithm>
#include <cmath>
#include <vector>
#include "math/vector.hpp"
#include <modm/math/geometry/vector.hpp>

namespace qkrt
{
    class Matrix
    {
        private:
        // Holds the rows and columns
        int rows;
        int columns;

        // Holds the data for the matrix
        std::vector<std::vector<double>> data;


        public:

        // Matrix definition
        Matrix(int rows, int columns);

        // Inverse the matrix
        Matrix inverse() const;

        // Transposes the matrix
        Matrix transpose() const;

        // Matrix multiplication
        Matrix operator*(const Matrix& other) const;

        // Matrix addition
        Matrix operator+(const Matrix& other) const;

        // Matrix subtraction
        Matrix operator-(const Matrix& other) const;

        // Multiply by a scalar
        Matrix operator*(double scalar) const;

        // Identity matrix
        static Matrix identity(int size);

        // Gets the rows and columns of the matrix
        int getRows() const { return rows; }
        int getColumns() const { return columns; }

        // Element access
        double& operator()(int row, int column);
        double operator()(int row, int column) const;
    };
}

