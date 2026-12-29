#pragma once

#include <zephyr/kernel.h>
#include <stdlib.h>
#include <cmath>
#include <cstddef>
#include <type_traits>


#define PI 3.14159265f

float calculateDeltaYaw(float curr_yaw, float des_yaw);

float capAngle(float curr_angle);

float degreesToRadians(float degrees);

float radiansToDegrees(float radians);


/**
* @brief Returns the current microsecond ticks
*/
uint64_t now_us();

template <std::size_t Rows, std::size_t Cols, typename T = float>
struct Matrix {
    static_assert(Rows > 0 && Cols > 0,
                  "Matrix dimensions must be positive");

    static_assert(std::is_arithmetic_v<T>,
                  "Matrix elements must be arithmetic types");

    T data[Rows][Cols]{};

    // Element access
    constexpr T& operator()(std::size_t r, std::size_t c) {
        return data[r][c];
    }

    constexpr const T& operator()(
        std::size_t r, std::size_t c
    ) const {
        return data[r][c];
    }

    // Matrix multiplication
    template <std::size_t OtherCols>
    constexpr Matrix<Rows, OtherCols, T> operator*(
        
        const Matrix<Cols, OtherCols, T>& rhs   // rightSide matrix must match left's type, and # of columns
                                                // i.e. (M x N) X ( N x P) for valid matrix multiplication
    ) const {
        Matrix<Rows, OtherCols, T> result{};

        for (std::size_t i = 0; i < Rows; ++i) { 
            for (std::size_t j = 0; j < OtherCols; ++j) {
                for (std::size_t k = 0; k < Cols; ++k) { // Iterates thru dot product terms
                    result(i, j) += data[i][k] * rhs(k, j);
                }
            }
        }

        return result;
    }

    // Transpose
    constexpr Matrix<Cols, Rows, T> transpose() const {
        Matrix<Cols, Rows, T> result{};

        for (std::size_t i = 0; i < Rows; ++i) {
            for (std::size_t j = 0; j < Cols; ++j) {
                result(j, i) = data[i][j];
            }
        }

        return result;
    }
};
