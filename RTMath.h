#ifndef _RTMATH_H_
#define _RTMATH_H_

#include <cstdint>
#include <cmath>

#define RTMATH_USE_DOUBLE

#ifdef RTMATH_USE_DOUBLE
typedef double RTFLOAT;
#else
typedef float RTFLOAT;
#endif


class RTVector3 {
public:
    RTVector3() { 
        m_data[0] = 0.0; 
        m_data[1] = 0.0; 
        m_data[2] = 0.0; 
    }

    RTVector3(RTFLOAT x, RTFLOAT y, RTFLOAT z) { 
        m_data[0] = x; 
        m_data[1] = y; 
        m_data[2] = z; 
    }

    inline RTFLOAT x() const { return m_data[0]; }
    inline RTFLOAT y() const { return m_data[1]; }
    inline RTFLOAT z() const { return m_data[2]; }
    inline RTFLOAT data(const int i) const { return m_data[i]; }

    RTVector3& operator =(const RTVector3& vec)
    {
        if (this == &vec)
            return *this;
        m_data[0] = vec.m_data[0];
        m_data[1] = vec.m_data[1];
        m_data[2] = vec.m_data[2];
        return *this;
    }

    inline const RTVector3& operator +=(RTVector3& vec) {
        m_data[0] += vec.m_data[0];
        m_data[1] += vec.m_data[1];
        m_data[2] += vec.m_data[2];
        return *this;
    }

    inline const RTVector3& operator -=(RTVector3& vec) {
        m_data[0] -= vec.m_data[0];
        m_data[1] -= vec.m_data[1];
        m_data[2] -= vec.m_data[2];
        return *this;
    }

    inline const RTVector3& operator *=(const RTFLOAT val) {
        m_data[0] *= val;
        m_data[1] *= val;
        m_data[2] *= val;
        return *this;
    }

    inline const RTVector3& operator /=(const RTFLOAT val) {
        m_data[0] /= val;
        m_data[1] /= val;
        m_data[2] /= val;
        return *this;
    }

    inline const RTVector3 operator +(const RTVector3& vec) const {
        return RTVector3(
            m_data[0] + vec.m_data[0], 
            m_data[1] + vec.m_data[1], 
            m_data[2] + vec.m_data[2]
        );
    }

    inline const RTVector3 operator -(const RTVector3& vec) const {
        return RTVector3(
            m_data[0] - vec.m_data[0], 
            m_data[1] - vec.m_data[1], 
            m_data[2] - vec.m_data[2]
        );
    }

    inline const RTVector3 operator *(const RTFLOAT val) const {
        return RTVector3(
            m_data[0] * val, 
            m_data[1] * val, 
            m_data[2] * val
        );
    }

    inline const RTVector3 operator /(const RTFLOAT val) const {
        return RTVector3(
            m_data[0] / val, 
            m_data[1] / val, 
            m_data[2] / val
        );
    }

private:
    RTFLOAT m_data[3];
};

#endif // _RTMATH_H_