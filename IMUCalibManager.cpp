#include "IMUCalibManager.h"
#include <cmath>
#include <cstring>
#include <cstdio>
#include <algorithm>
#if defined(__linux__) || defined(__unix__)
#include <unistd.h>
#endif

IMUCalibManager::IMUCalibManager() 
    : m_thread(nullptr), m_running(false), m_isCalibrating(false),
      m_pushIdx(0), m_popIdx(0),
      m_historyIdx(0), m_historyCount(0), m_aSum(0), m_aSumSq(0),
      m_gSum(0), m_gSumSq(0), m_matrixComputed(false), m_calibValid(false) 
{
    m_boardRollOffset = 0.0;
    m_boardPitchOffset = 0.0;
    
    m_gyroBias.v[0] = 0.0;
    m_gyroBias.v[1] = 0.0;
    m_gyroBias.v[2] = 0.0;

    memset(m_accelMagHistory, 0, sizeof(m_accelMagHistory));
    memset(m_gyroMagHistory, 0, sizeof(m_gyroMagHistory));
    
    loadMatrixFromFile("imu_accel_matrix.ini");
    resetStatus();
}

IMUCalibManager::~IMUCalibManager() {
    stopThread();
}

bool IMUCalibManager::resetStatus() {
    std::lock_guard<std::mutex> lock(m_statusMutex);
    
    for (int i = 0; i < 6; i++) {
        m_caliStatus.caliProgress[i] = 0;
        m_sideDone[i] = false;
        m_sideCounts[i] = 0;
        m_faceSum[i] = RTVector3(0, 0, 0);
        m_faceAvg[i] = RTVector3(0, 0, 0);
    }
    
    m_caliStatus.caliSta = CALI_STA_IDLE;
    m_caliStatus.caliStep = CALI_STEP_IDLE;
    m_caliStatus.caliType = CALI_TYPE_IDLE;
    m_caliStatus.caliStaCode.all = 0;

    m_levelSum = RTVector3(0, 0, 0);
    m_gyroSum = RTVector3(0, 0, 0); 
    m_levelSampleCount = 0;
    m_lastAccel = RTVector3(0, 0, 0);

    m_historyIdx = 0;
    m_historyCount = 0;
    m_aSum = m_aSumSq = m_gSum = m_gSumSq = 0;

    m_calibrationStartTime = std::chrono::steady_clock::time_point::min();
    m_lastVibrationTime = std::chrono::steady_clock::time_point::min();

    {
        std::lock_guard<std::mutex> dLock(m_dataMutex);
        m_pushIdx = 0;
        m_popIdx = 0;
    }
    
    return true;
}

void IMUCalibManager::startThread() {
    if (!m_running.load()) {
        m_running.store(true);
        m_thread = new std::thread(&IMUCalibManager::threadFunc, this);
    }
}

void IMUCalibManager::stopThread() {
    m_running.store(false);
    m_sleepCV.notify_all();
    if (m_thread && m_thread->joinable()) {
        m_thread->join();
        delete m_thread;
        m_thread = nullptr;
    }
}

void IMUCalibManager::pushData(const IMUDataPoint& data) {
    if (!m_isCalibrating.load(std::memory_order_acquire))
        return;
    
    std::lock_guard<std::mutex> lock(m_dataMutex);
    
    m_ringBuffer[m_pushIdx] = data;
    m_pushIdx = (m_pushIdx + 1) % RING_BUFFER_SIZE;
    
    if (m_pushIdx == m_popIdx) {
        m_popIdx = (m_popIdx + 1) % RING_BUFFER_SIZE;
    }
}

void IMUCalibManager::threadFunc() {
    std::vector<IMUDataPoint> localData;
    localData.reserve(RING_BUFFER_SIZE); 

    while (m_running.load()) {
        {
            std::unique_lock<std::mutex> lock(m_sleepMutex);
            m_sleepCV.wait_for(lock, std::chrono::milliseconds(20));
        }
        localData.clear();
        {
            std::lock_guard<std::mutex> lock(m_dataMutex);
            while (m_popIdx != m_pushIdx) {
                localData.push_back(m_ringBuffer[m_popIdx]);
                m_popIdx = (m_popIdx + 1) % RING_BUFFER_SIZE;
            }
        }
        for (const auto& data : localData) {
            processData(data);
        }

        update(); 
    }
}

bool IMUCalibManager::startAccelCalib() {
    if (m_caliStatus.caliSta == CALI_STA_IDLE || m_caliStatus.caliSta == CALI_STA_DONE || m_caliStatus.caliSta == CALI_STA_ERR) {
        resetStatus();
        std::lock_guard<std::mutex> lock(m_statusMutex);
        m_calibValid = false;
        m_matrixComputed = false;
        m_calibrationStartTime = std::chrono::steady_clock::now(); 
        m_caliStatus.caliSta = CALI_STA_OBSERVERING;
        m_caliStatus.caliStep = CALI_STEP_IDLE;
        m_caliStatus.caliType = CALI_TYPE_ACC_SIX_POINT;
        m_isCalibrating.store(true, std::memory_order_release);
        return true; 
    }
    return false;
}

bool IMUCalibManager::startLevelCalib() {
    if (m_caliStatus.caliSta == CALI_STA_IDLE || m_caliStatus.caliSta == CALI_STA_DONE || m_caliStatus.caliSta == CALI_STA_ERR) {
        resetStatus();
        std::lock_guard<std::mutex> lock(m_statusMutex);
        m_calibrationStartTime = std::chrono::steady_clock::now(); 
        m_caliStatus.caliSta = CALI_STA_OBSERVERING;
        m_caliStatus.caliStep = CALI_STEP_IDLE;
        m_caliStatus.caliType = CALI_TYPE_IMU_ORTH;
        m_isCalibrating.store(true, std::memory_order_release);
        return true;
    }
    return false;
}

bool IMUCalibManager::startStaticGyroCalib() {
    if (m_caliStatus.caliSta == CALI_STA_IDLE || m_caliStatus.caliSta == CALI_STA_DONE || m_caliStatus.caliSta == CALI_STA_ERR) {
        resetStatus();
        std::lock_guard<std::mutex> lock(m_statusMutex);
        m_calibrationStartTime = std::chrono::steady_clock::now(); 
        m_caliStatus.caliSta = CALI_STA_OBSERVERING;
        m_caliStatus.caliStep = CALI_STEP_IDLE;
        m_caliStatus.caliType = CALI_TYPE_GYRO_STATIC;
        m_isCalibrating.store(true, std::memory_order_release);
        return true;
    }
    return false;
}

bool IMUCalibManager::stopCalib() {
    resetStatus();
    m_isCalibrating.store(false, std::memory_order_release);
    return true;
}

bool IMUCalibManager::detectVibration(const RTVector3& accel, const RTVector3& gyro) {
    RTFLOAT aMag = sqrt(accel.x()*accel.x() + accel.y()*accel.y() + accel.z()*accel.z());
    RTFLOAT gMag = sqrt(gyro.x()*gyro.x() + gyro.y()*gyro.y() + gyro.z()*gyro.z());

    if (m_historyCount == m_windowSize) {
        RTFLOAT aOld = m_accelMagHistory[m_historyIdx];
        m_aSum -= aOld; m_aSumSq -= aOld * aOld;

        RTFLOAT gOld = m_gyroMagHistory[m_historyIdx];
        m_gSum -= gOld; m_gSumSq -= gOld * gOld;
    } else {
        m_historyCount++;
    }

    m_accelMagHistory[m_historyIdx] = aMag;
    m_aSum += aMag; m_aSumSq += aMag * aMag;

    m_gyroMagHistory[m_historyIdx] = gMag;
    m_gSum += gMag; m_gSumSq += gMag * gMag;

    m_historyIdx = (m_historyIdx + 1) % m_windowSize;

    if (m_historyCount < m_windowSize) return true; 

    auto getStdDev = [](RTFLOAT sum, RTFLOAT sumSq, size_t n) {
        RTFLOAT mean = sum / (RTFLOAT)n;
        RTFLOAT var = (sumSq / (RTFLOAT)n) - (mean * mean);
        return sqrt(fmax((RTFLOAT)0.0, var));
    };

    RTFLOAT aStd = getStdDev(m_aSum, m_aSumSq, m_windowSize);
    RTFLOAT gStd = getStdDev(m_gSum, m_gSumSq, m_windowSize);

    if (aStd > ACCEL_VAR_LIMIT) m_caliStatus.caliStaCode._.ACC_VAR_OVERLOAD_ERR = 1;
    else m_caliStatus.caliStaCode._.ACC_VAR_OVERLOAD_ERR = 0;

    if (gStd > GYRO_E_LIMIT || gMag > GYRO_MAG_LIMIT) m_caliStatus.caliStaCode._.GYRO_E_OVERLOAD_ERR = 1;
    else m_caliStatus.caliStaCode._.GYRO_E_OVERLOAD_ERR = 0;

    return (m_caliStatus.caliStaCode._.ACC_VAR_OVERLOAD_ERR || m_caliStatus.caliStaCode._.GYRO_E_OVERLOAD_ERR);
}

void IMUCalibManager::processData(const IMUDataPoint& data) {
    RTVector3 accel = data.accel;
    RTVector3 gyro = data.gyro;

    RTFLOAT ax = accel.x();
    RTFLOAT ay = accel.y();
    RTFLOAT az = accel.z();

    RTFLOAT dtX = fabs(ax - m_lastAccel.x());
    RTFLOAT dtY = fabs(ay - m_lastAccel.y());
    RTFLOAT dtZ = fabs(az - m_lastAccel.z());
    m_lastAccel = accel;

    {
        std::lock_guard<std::mutex> lock(m_statusMutex);
        
        if (m_caliStatus.caliSta == CALI_STA_IDLE || 
            m_caliStatus.caliSta == CALI_STA_COMPUTING ||
            m_caliStatus.caliSta == CALI_STA_SAVING ||
            m_caliStatus.caliSta == CALI_STA_DONE || 
            m_caliStatus.caliSta == CALI_STA_ERR) {
            return;
        }

        bool vibrating = detectVibration(accel, gyro);

        if (dtX > ACCEL_DT_LIMIT || dtY > ACCEL_DT_LIMIT || dtZ > ACCEL_DT_LIMIT) {
            vibrating = true;
            m_caliStatus.caliStaCode._.ACC_DT_OVERLOAD_ERR = 1;
        } else {
            m_caliStatus.caliStaCode._.ACC_DT_OVERLOAD_ERR = 0;
        }

        auto now = std::chrono::steady_clock::now();

        if (vibrating) {
            m_lastVibrationTime = now; 
            if (m_caliStatus.caliSta == CALI_STA_SAMPLING) {
                if (m_caliStatus.caliType == CALI_TYPE_ACC_SIX_POINT) {
                    for (int i = 0; i < 6; i++) {
                        if (!m_sideDone[i]) {
                            m_sideCounts[i] = 0;
                            m_faceSum[i] = RTVector3(0, 0, 0);
                        }
                    }
                } else if (m_caliStatus.caliType == CALI_TYPE_IMU_ORTH) {
                    m_levelSampleCount = 0;
                    m_levelSum = RTVector3(0, 0, 0);
                    m_gyroSum = RTVector3(0, 0, 0); 
                } else if (m_caliStatus.caliType == CALI_TYPE_GYRO_STATIC) { // 处理陀螺仪静止校准振动情况
                    m_levelSampleCount = 0;
                    m_gyroSum = RTVector3(0, 0, 0); 
                }
            }
            m_caliStatus.caliSta = CALI_STA_OBSERVERING; 
            return; 
        }

        auto settleTime = std::chrono::duration_cast<std::chrono::milliseconds>(now - m_lastVibrationTime).count();
        if (settleTime < m_settleTimeMs) {
            m_caliStatus.caliSta = CALI_STA_OBSERVERING; 
            return; 
        }

        if (m_caliStatus.caliType == CALI_TYPE_ACC_SIX_POINT) {
            int currentSide = -1;
            
            if (fabs(ax - (RTFLOAT)1.0) <= ACCEL_EOFFSET_LIMIT && fabs(ay) <= ACCEL_EOFFSET_LIMIT && fabs(az) <= ACCEL_EOFFSET_LIMIT) currentSide = 0; 
            else if (fabs(ax - (RTFLOAT)(-1.0)) <= ACCEL_EOFFSET_LIMIT && fabs(ay) <= ACCEL_EOFFSET_LIMIT && fabs(az) <= ACCEL_EOFFSET_LIMIT) currentSide = 1; 
            else if (fabs(ax) <= ACCEL_EOFFSET_LIMIT && fabs(ay - (RTFLOAT)1.0) <= ACCEL_EOFFSET_LIMIT && fabs(az) <= ACCEL_EOFFSET_LIMIT) currentSide = 2; 
            else if (fabs(ax) <= ACCEL_EOFFSET_LIMIT && fabs(ay - (RTFLOAT)(-1.0)) <= ACCEL_EOFFSET_LIMIT && fabs(az) <= ACCEL_EOFFSET_LIMIT) currentSide = 3; 
            else if (fabs(ax) <= ACCEL_EOFFSET_LIMIT && fabs(ay) <= ACCEL_EOFFSET_LIMIT && fabs(az - (RTFLOAT)1.0) <= ACCEL_EOFFSET_LIMIT) currentSide = 4; 
            else if (fabs(ax) <= ACCEL_EOFFSET_LIMIT && fabs(ay) <= ACCEL_EOFFSET_LIMIT && fabs(az - (RTFLOAT)(-1.0)) <= ACCEL_EOFFSET_LIMIT) currentSide = 5; 

            if (currentSide == -1) {
                m_caliStatus.caliStaCode._.PLACE_DIR_ERR = 1;
                m_caliStatus.caliSta = CALI_STA_OBSERVERING;
            } else {
                m_caliStatus.caliStaCode._.PLACE_DIR_ERR = 0;
                m_caliStatus.caliSta = CALI_STA_SAMPLING;

                if (!m_sideDone[currentSide]) {
                    switch (currentSide) {
                        case 0: m_caliStatus.caliStep = CALI_STEP_IMU_X_P; break;
                        case 1: m_caliStatus.caliStep = CALI_STEP_IMU_X_N; break;
                        case 2: m_caliStatus.caliStep = CALI_STEP_IMU_Y_P; break;
                        case 3: m_caliStatus.caliStep = CALI_STEP_IMU_Y_N; break;
                        case 4: m_caliStatus.caliStep = CALI_STEP_IMU_Z_P; break;
                        case 5: m_caliStatus.caliStep = CALI_STEP_IMU_Z_N; break;
                    }

                    m_faceSum[currentSide] += accel;

                    if (++m_sideCounts[currentSide] >= m_targetCounts) {
                        m_sideDone[currentSide] = true;
                        m_caliStatus.caliProgress[currentSide] = 100;
                        m_faceAvg[currentSide] = m_faceSum[currentSide] / (RTFLOAT)m_targetCounts;
                    } else {
                        int actualProgress = (m_sideCounts[currentSide] * 100) / m_targetCounts;
                        if (actualProgress > m_caliStatus.caliProgress[currentSide]) {
                            m_caliStatus.caliProgress[currentSide] = actualProgress;
                        }
                    }
                }
            }

            int doneCount = 0;
            for(int i = 0; i < 6; i++) {
                if(m_sideDone[i]) doneCount++;
            }

            if (doneCount == 6) {
                m_caliStatus.caliStep = CALI_STEP_DATA_PROCESS;
                m_caliStatus.caliSta = CALI_STA_COMPUTING; 
            }

        } else if (m_caliStatus.caliType == CALI_TYPE_IMU_ORTH) {
            
            RTFLOAT roll = atan2(ay, az) * (RTFLOAT)57.29578;
            RTFLOAT pitch = atan2(-ax, sqrt(ay*ay + az*az)) * (RTFLOAT)57.29578;

            if (fabs(roll) > DIPANGLE_LIMIT || fabs(pitch) > DIPANGLE_LIMIT) {
                m_caliStatus.caliStaCode._.DIPANGLE_OVERLOAD_ERR = 1;
                m_caliStatus.caliSta = CALI_STA_OBSERVERING;
            } else if (fabs(ax) > ACCEL_EOFFSET_LIMIT || fabs(ay) > ACCEL_EOFFSET_LIMIT || fabs(az - (RTFLOAT)1.0) > ACCEL_EOFFSET_LIMIT) {
                m_caliStatus.caliStaCode._.PLACE_DIR_ERR = 1;
                m_caliStatus.caliSta = CALI_STA_OBSERVERING;
            } else {
                m_caliStatus.caliStaCode._.DIPANGLE_OVERLOAD_ERR = 0;
                m_caliStatus.caliStaCode._.PLACE_DIR_ERR = 0;
                
                m_caliStatus.caliSta = CALI_STA_SAMPLING;
                m_caliStatus.caliStep = CALI_STEP_IMU_ORTH;
                
                m_levelSum += accel;
                m_gyroSum += gyro;
                m_levelSampleCount++;
                
                int actualOrthProgress = (int)((m_levelSampleCount / (RTFLOAT)m_targetCounts) * 100); 
                if (actualOrthProgress > m_caliStatus.caliProgress[0]) {
                    m_caliStatus.caliProgress[0] = actualOrthProgress;
                }
                
                if (m_levelSampleCount >= m_targetCounts) {
                    m_caliStatus.caliStep = CALI_STEP_DATA_PROCESS;
                    m_caliStatus.caliSta = CALI_STA_COMPUTING;
                }
            }
        } else if (m_caliStatus.caliType == CALI_TYPE_GYRO_STATIC) {
            m_caliStatus.caliSta = CALI_STA_SAMPLING;
            m_caliStatus.caliStep = CALI_STEP_GYRO_STATIC;
            
            m_gyroSum += gyro;
            m_levelSampleCount++;
            
            int actualProgress = (int)((m_levelSampleCount / (RTFLOAT)m_gyroTargetCounts) * 100); 
            if (actualProgress > m_caliStatus.caliProgress[0]) {
                m_caliStatus.caliProgress[0] = actualProgress;
            }
            
            if (m_levelSampleCount >= m_gyroTargetCounts) {
                m_caliStatus.caliStep = CALI_STEP_DATA_PROCESS;
                m_caliStatus.caliSta = CALI_STA_COMPUTING;
            }
        }
    }
}

void IMUCalibManager::update() {
    CaliState_e currentState;
    CaliType_e currentType;

    {
        std::lock_guard<std::mutex> lock(m_statusMutex);
        currentState = m_caliStatus.caliSta;
        currentType = m_caliStatus.caliType;
        
        if (currentState == CALI_STA_OBSERVERING || currentState == CALI_STA_SAMPLING) {
            auto now = std::chrono::steady_clock::now();
            auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(now - m_calibrationStartTime).count();
            if (elapsed > m_timeoutSeconds) {
                m_caliStatus.caliSta = CALI_STA_ERR;
                m_caliStatus.caliStaCode._.CALI_TIMEOUT_ERR = 1;
                m_isCalibrating.store(false, std::memory_order_release);
                return;
            }
        }
    }

    if (currentState == CALI_STA_COMPUTING) {
        bool compute_ok = true;
        if (currentType == CALI_TYPE_ACC_SIX_POINT) {
            compute_ok = computeCalibrationMatrix();
        } 
        
        {
            std::lock_guard<std::mutex> lock(m_statusMutex);
            if (compute_ok) {
                m_caliStatus.caliSta = CALI_STA_SAVING;
            } else {
                m_caliStatus.caliSta = CALI_STA_ERR;
                m_isCalibrating.store(false, std::memory_order_release);
            }
        }
    } 
    else if (currentState == CALI_STA_SAVING) {
        if (currentType == CALI_TYPE_ACC_SIX_POINT) {
            m_calibValid = false;
            m_boardRollOffset = 0.0;
            m_boardPitchOffset = 0.0;
            saveMatrixToFile("imu_accel_matrix.ini", m_calibValid);
        } else if (currentType == CALI_TYPE_IMU_ORTH) {
            if (!m_matrixComputed) {
                std::lock_guard<std::mutex> lock(m_statusMutex);
                m_caliStatus.caliSta = CALI_STA_ERR;
                m_caliStatus.caliStaCode._.COMPUTE_ERR = 1;
                m_isCalibrating.store(false, std::memory_order_release);
                return;
            }
            
            RTVector3 avgAccel(m_levelSum.x() / (RTFLOAT)m_targetCounts, m_levelSum.y() / (RTFLOAT)m_targetCounts, m_levelSum.z() / (RTFLOAT)m_targetCounts);
            
            RTVector3 avgGyro(m_gyroSum.x() / (RTFLOAT)m_targetCounts, m_gyroSum.y() / (RTFLOAT)m_targetCounts, m_gyroSum.z() / (RTFLOAT)m_targetCounts);
            m_gyroBias.v[0] = avgGyro.x();
            m_gyroBias.v[1] = avgGyro.y();
            m_gyroBias.v[2] = avgGyro.z();

            RTFLOAT cx = m_calibGain.m[0][0] * (avgAccel.x() - m_calibBias.v[0]) + m_calibGain.m[0][1] * (avgAccel.y() - m_calibBias.v[1]) + m_calibGain.m[0][2] * (avgAccel.z() - m_calibBias.v[2]);
            RTFLOAT cy = m_calibGain.m[1][0] * (avgAccel.x() - m_calibBias.v[0]) + m_calibGain.m[1][1] * (avgAccel.y() - m_calibBias.v[1]) + m_calibGain.m[1][2] * (avgAccel.z() - m_calibBias.v[2]);
            RTFLOAT cz = m_calibGain.m[2][0] * (avgAccel.x() - m_calibBias.v[0]) + m_calibGain.m[2][1] * (avgAccel.y() - m_calibBias.v[1]) + m_calibGain.m[2][2] * (avgAccel.z() - m_calibBias.v[2]);
            
            m_boardRollOffset = atan2(cy, cz);
            m_boardPitchOffset = atan2(-cx, sqrt(cy * cy + cz * cz));

            m_calibValid = true;
            saveMatrixToFile("imu_accel_matrix.ini", m_calibValid);
        } else if (currentType == CALI_TYPE_GYRO_STATIC) {
            RTVector3 avgGyro(m_gyroSum.x() / (RTFLOAT)m_gyroTargetCounts, 
                              m_gyroSum.y() / (RTFLOAT)m_gyroTargetCounts, 
                              m_gyroSum.z() / (RTFLOAT)m_gyroTargetCounts);
            m_gyroBias.v[0] = avgGyro.x();
            m_gyroBias.v[1] = avgGyro.y();
            m_gyroBias.v[2] = avgGyro.z();

            saveMatrixToFile("imu_accel_matrix.ini", m_calibValid);
        }

        {
            std::lock_guard<std::mutex> lock(m_statusMutex);
            m_caliStatus.caliSta = CALI_STA_DONE;
            m_isCalibrating.store(false, std::memory_order_release);
        }
    }
}

bool IMUCalibManager::solveLinearSystem(RTFLOAT A[6][6], RTFLOAT b[6], RTFLOAT x[6]) {
    RTFLOAT mat[6][7];
    RTFLOAT scale[6];
    
    for (int i = 0; i < 6; i++) {
        RTFLOAT max_val = 0.0;
        for (int j = 0; j < 6; j++) {
            if (std::abs(A[i][j]) > max_val) max_val = std::abs(A[i][j]);
        }
        if (max_val < (RTFLOAT)1e-12) return false; 
        
        scale[i] = (RTFLOAT)1.0 / max_val;
        for (int j = 0; j < 6; j++) mat[i][j] = A[i][j] * scale[i];
        mat[i][6] = b[i] * scale[i];
    }
    
    for (int i = 0; i < 6; i++) {
        int pivot = i;
        for (int j = i + 1; j < 6; j++) {
            if (std::abs(mat[j][i]) > std::abs(mat[pivot][i])) pivot = j;
        }
        if (std::abs(mat[pivot][i]) < (RTFLOAT)1e-10) return false;
        
        if (pivot != i) {
            for (int j = 0; j <= 6; j++) std::swap(mat[i][j], mat[pivot][j]);
        }
        
        for (int j = i + 1; j < 6; j++) {
            RTFLOAT factor = mat[j][i] / mat[i][i];
            for (int k = i; k <= 6; k++) {
                mat[j][k] -= factor * mat[i][k];
            }
        }
    }
    
    for (int i = 5; i >= 0; i--) {
        RTFLOAT sum = 0;
        for (int j = i + 1; j < 6; j++) sum += mat[i][j] * x[j];
        x[i] = (mat[i][6] - sum) / mat[i][i];
    }
    return true;
}

bool IMUCalibManager::computeCalibrationMatrix() {
    RTFLOAT LS_A[6][6] = {0};
    RTFLOAT LS_b[6] = {0};

    for (int k = 0; k < 6; k++) {
        RTFLOAT dx = m_faceAvg[k].x();
        RTFLOAT dy = m_faceAvg[k].y();
        RTFLOAT dz = m_faceAvg[k].z();
        RTFLOAT row[6] = {dx * dx, dy * dy, dz * dz, dx, dy, dz};
        
        for (int i = 0; i < 6; i++) {
            LS_b[i] += row[i] * (RTFLOAT)1.0; 
            for (int j = 0; j < 6; j++) {
                LS_A[i][j] += row[i] * row[j];
            }
        }
    }

    RTFLOAT X[6];
    bool ls_success = solveLinearSystem(LS_A, LS_b, X);

    if (ls_success) {
        RTFLOAT p1 = X[0], p2 = X[1], p3 = X[2];
        RTFLOAT p4 = X[3], p5 = X[4], p6 = X[5];
        
        RTFLOAT bx = -p4 / ((RTFLOAT)2.0 * p1);
        RTFLOAT by = -p5 / ((RTFLOAT)2.0 * p2);
        RTFLOAT bz = -p6 / ((RTFLOAT)2.0 * p3);

        RTFLOAT C = (RTFLOAT)1.0 / ((RTFLOAT)1.0 + p1 * bx * bx + p2 * by * by + p3 * bz * bz);
        
        RTFLOAT sx = sqrt(std::abs(p1 * C));
        RTFLOAT sy = sqrt(std::abs(p2 * C));
        RTFLOAT sz = sqrt(std::abs(p3 * C));

        if (sx < (RTFLOAT)0.5 || sx > (RTFLOAT)2.0 || sy < (RTFLOAT)0.5 || sy > (RTFLOAT)2.0 || sz < (RTFLOAT)0.5 || sz > (RTFLOAT)2.0 || 
            std::isnan(sx) || std::isnan(sy) || std::isnan(sz)) {
            ls_success = false;
        } else {
            m_calibBias.v[0] = bx;
            m_calibBias.v[1] = by;
            m_calibBias.v[2] = bz;

            m_calibGain.m[0][0] = sx;
            m_calibGain.m[1][1] = sy;
            m_calibGain.m[2][2] = sz;

            m_calibGain.m[0][1] = 0.0;
            m_calibGain.m[0][2] = 0.0;
            m_calibGain.m[1][0] = 0.0;
            m_calibGain.m[1][2] = 0.0;
            m_calibGain.m[2][0] = 0.0;
            m_calibGain.m[2][1] = 0.0;

            bool valid = true;
            const RTFLOAT MAX_ALLOWED_ERROR = 0.05;

            for (int i = 0; i < 6; i++) {
                RTVector3 raw = m_faceAvg[i];
                RTFLOAT cx = m_calibGain.m[0][0] * (raw.x() - m_calibBias.v[0]);
                RTFLOAT cy = m_calibGain.m[1][1] * (raw.y() - m_calibBias.v[1]);
                RTFLOAT cz = m_calibGain.m[2][2] * (raw.z() - m_calibBias.v[2]);               
                
                RTFLOAT mag = sqrt(cx*cx + cy*cy + cz*cz);
                if (fabs(mag - (RTFLOAT)1.0) > MAX_ALLOWED_ERROR) {
                    valid = false;
                    break;
                }
            }

            if (!valid) {
                ls_success = false;
                std::lock_guard<std::mutex> lock(m_statusMutex);
                m_caliStatus.caliStaCode._.CALIDATA_CHECK_ERR = 1; 
            } else {
                m_matrixComputed = true;
            } 
        }
    }

    if (!ls_success) {
        std::lock_guard<std::mutex> lock(m_statusMutex);
        if (m_caliStatus.caliStaCode._.CALIDATA_CHECK_ERR == 0) {
            m_caliStatus.caliStaCode._.COMPUTE_ERR = 1;
        }
    }

    return ls_success;
}

CaliStatus_t IMUCalibManager::getCaliStatus() {
    std::lock_guard<std::mutex> lock(m_statusMutex);
    return m_caliStatus;
}

void IMUCalibManager::saveMatrixToFile(const char* filepath, bool isValid) {
    if (!m_matrixComputed && m_caliStatus.caliType != CALI_TYPE_GYRO_STATIC)
        return;

    FILE *fp = fopen(filepath, "w");
    if (!fp)
        return;

    fprintf(fp, "# ====================================================\n");
    fprintf(fp, "# IMU Calibration Matrix Data\n");
    fprintf(fp, "# ====================================================\n\n");
    
    fprintf(fp, "AccelCalMatrixValid=%s\n\n", isValid ? "true" : "false");

    fprintf(fp, "# 3x3 Scale and Misalignment Matrix (M)\n");
    fprintf(fp, "# Calibrated = M * (Raw - Bias)\n");
    fprintf(fp, "ScaleMatrix = [\n");

    fprintf(fp, "  %10.7f, %10.7f, %10.7f\n", (double)m_calibGain.m[0][0], (double)m_calibGain.m[0][1], (double)m_calibGain.m[0][2]);
    fprintf(fp, "  %10.7f, %10.7f, %10.7f\n", (double)m_calibGain.m[1][0], (double)m_calibGain.m[1][1], (double)m_calibGain.m[1][2]);
    fprintf(fp, "  %10.7f, %10.7f, %10.7f\n", (double)m_calibGain.m[2][0], (double)m_calibGain.m[2][1], (double)m_calibGain.m[2][2]);
    fprintf(fp, "]\n\n");

    fprintf(fp, "# 3x1 Accel Bias / Offset Vector (B)\n");
    fprintf(fp, "BiasVector = [\n");
    fprintf(fp, "  %10.7f\n", (double)m_calibBias.v[0]);
    fprintf(fp, "  %10.7f\n", (double)m_calibBias.v[1]);
    fprintf(fp, "  %10.7f\n", (double)m_calibBias.v[2]);
    fprintf(fp, "]\n\n");

    fprintf(fp, "# 3x1 Gyro Bias Vector\n");
    fprintf(fp, "GyroBiasVector = [\n");
    fprintf(fp, "  %10.7f\n", (double)m_gyroBias.v[0]);
    fprintf(fp, "  %10.7f\n", (double)m_gyroBias.v[1]);
    fprintf(fp, "  %10.7f\n", (double)m_gyroBias.v[2]);
    fprintf(fp, "]\n\n");
    
    fprintf(fp, "# Level Calibration Trim (Radians)\n");
    fprintf(fp, "BoardRollOffset=%10.7f\n", (double)m_boardRollOffset);
    fprintf(fp, "BoardPitchOffset=%10.7f\n", (double)m_boardPitchOffset);
    fflush(fp);
    #if defined(__linux__) || defined(__unix__)
        fsync(fileno(fp)); 
    #endif
    fclose(fp);
}

bool IMUCalibManager::loadMatrixFromFile(const char* filepath) {
    FILE *fp = fopen(filepath, "r");
    if (!fp) return false;

    char line[256];
    bool valid = false;
    bool hasMatrix = false;
    
    m_boardRollOffset = 0.0;
    m_boardPitchOffset = 0.0;
    while (fgets(line, sizeof(line), fp)) {
        if (strstr(line, "AccelCalMatrixValid=true")) {
            valid = true;
        } else if (strstr(line, "ScaleMatrix = [")) {
            for (int i = 0; i < 3; i++) {
                if (fgets(line, sizeof(line), fp)) {
                    double t0, t1, t2;
                    sscanf(line, " %lf, %lf, %lf", &t0, &t1, &t2);
                    m_calibGain.m[i][0] = (RTFLOAT)t0;
                    m_calibGain.m[i][1] = (RTFLOAT)t1;
                    m_calibGain.m[i][2] = (RTFLOAT)t2;
                }
            }
            hasMatrix = true;
        } else if (strstr(line, "BiasVector = [")) {
            for (int i = 0; i < 3; i++) {
                if (fgets(line, sizeof(line), fp)) {
                    double t0;
                    sscanf(line, " %lf", &t0);
                    m_calibBias.v[i] = (RTFLOAT)t0;
                }
            }
        } else if (strstr(line, "GyroBiasVector = [")) {
            for (int i = 0; i < 3; i++) {
                if (fgets(line, sizeof(line), fp)) {
                    double t0;
                    sscanf(line, " %lf", &t0);
                    m_gyroBias.v[i] = (RTFLOAT)t0;
                }
            }
        }
        else if (strstr(line, "BoardRollOffset=")) {
            double t0;
            sscanf(line, "BoardRollOffset=%lf", &t0);
            m_boardRollOffset = (RTFLOAT)t0;
        } else if (strstr(line, "BoardPitchOffset=")) {
            double t0;
            sscanf(line, "BoardPitchOffset=%lf", &t0);
            m_boardPitchOffset = (RTFLOAT)t0;
        }
    }
    fclose(fp);

    if (hasMatrix) {
        std::lock_guard<std::mutex> lock(m_statusMutex);
        m_matrixComputed = true;
    }
    
    m_calibValid = valid;
    return valid;
}

bool IMUCalibManager::loadFinalMatrixFromFile(const char* filepath, Matrix3x3& outAccelScaleMat, Vector3& outAccelBiasVec, Matrix3x3& outGyroRotMat, Vector3& outGyroBiasVec) {
    FILE *fp = fopen(filepath, "r");
    if (!fp) return false;

    char line[256];
    bool valid = false;
    Matrix3x3 gain = {{{1.0,0,0},{0,1.0,0},{0,0,1.0}}};
    Vector3 bias = {{0,0,0}};
    Vector3 gyroBias = {{0,0,0}}; 
    RTFLOAT rollOff = 0, pitchOff = 0;

    while (fgets(line, sizeof(line), fp)) {
        if (strstr(line, "AccelCalMatrixValid=true")) valid = true;
        else if (strstr(line, "ScaleMatrix = [")) {
            for (int i = 0; i < 3; i++) {
                if (fgets(line, sizeof(line), fp)) {
                    double t0, t1, t2; sscanf(line, " %lf, %lf, %lf", &t0, &t1, &t2);
                    gain.m[i][0] = (RTFLOAT)t0; gain.m[i][1] = (RTFLOAT)t1; gain.m[i][2] = (RTFLOAT)t2;
                }
            }
        }
        else if (strstr(line, "BiasVector = [")) {
            for (int i = 0; i < 3; i++) {
                if (fgets(line, sizeof(line), fp)) {
                    double t0; sscanf(line, " %lf", &t0);
                    bias.v[i] = (RTFLOAT)t0;
                }
            }
        }
        else if (strstr(line, "GyroBiasVector = [")) {
            for (int i = 0; i < 3; i++) {
                if (fgets(line, sizeof(line), fp)) {
                    double t0; sscanf(line, " %lf", &t0);
                    gyroBias.v[i] = (RTFLOAT)t0;
                }
            }
        }
        else if (strstr(line, "BoardRollOffset=")) {
            double t0; sscanf(line, "BoardRollOffset=%lf", &t0); rollOff = (RTFLOAT)t0;
        }
        else if (strstr(line, "BoardPitchOffset=")) {
            double t0; sscanf(line, "BoardPitchOffset=%lf", &t0); pitchOff = (RTFLOAT)t0;
        }
    }
    fclose(fp);

    if (!valid) return false;

    outAccelBiasVec = bias;
    outGyroBiasVec = gyroBias;

    RTFLOAT cr = cos(-rollOff), sr = sin(-rollOff);
    RTFLOAT cp = cos(-pitchOff), sp = sin(-pitchOff);
    Matrix3x3 rotMat;
    rotMat.m[0][0] = cp;           rotMat.m[0][1] = 0.0;  rotMat.m[0][2] = -sp;
    rotMat.m[1][0] = sr * sp;      rotMat.m[1][1] = cr;   rotMat.m[1][2] = sr * cp;
    rotMat.m[2][0] = cr * sp;      rotMat.m[2][1] = -sr;  rotMat.m[2][2] = cr * cp;
    
    outGyroRotMat = rotMat;
    
    for(int i = 0; i < 3; i++) {
        for(int j = 0; j < 3; j++) {
            outAccelScaleMat.m[i][j] = rotMat.m[i][0] * gain.m[0][j] + 
                                       rotMat.m[i][1] * gain.m[1][j] + 
                                       rotMat.m[i][2] * gain.m[2][j];
        }
    }
    return true;
}

void IMUCalibManager::applyIMUCalibration(
    const RTVector3& rawAccel, const RTVector3& rawGyro,
    const Matrix3x3& accelScaleMat, const Vector3& accelBias,
    const Matrix3x3& gyroRotMat, const Vector3& gyroBias,
    RTVector3& correctedAccel, RTVector3& correctedGyro) 
{
    RTFLOAT ax = rawAccel.x() - accelBias.v[0];
    RTFLOAT ay = rawAccel.y() - accelBias.v[1];
    RTFLOAT az = rawAccel.z() - accelBias.v[2];

    correctedAccel = RTVector3(
        accelScaleMat.m[0][0] * ax + accelScaleMat.m[0][1] * ay + accelScaleMat.m[0][2] * az,
        accelScaleMat.m[1][0] * ax + accelScaleMat.m[1][1] * ay + accelScaleMat.m[1][2] * az,
        accelScaleMat.m[2][0] * ax + accelScaleMat.m[2][1] * ay + accelScaleMat.m[2][2] * az
    );

    RTFLOAT gx = rawGyro.x() - gyroBias.v[0];
    RTFLOAT gy = rawGyro.y() - gyroBias.v[1];
    RTFLOAT gz = rawGyro.z() - gyroBias.v[2];

    correctedGyro = RTVector3(
        gyroRotMat.m[0][0] * gx + gyroRotMat.m[0][1] * gy + gyroRotMat.m[0][2] * gz,
        gyroRotMat.m[1][0] * gx + gyroRotMat.m[1][1] * gy + gyroRotMat.m[1][2] * gz,
        gyroRotMat.m[2][0] * gx + gyroRotMat.m[2][1] * gy + gyroRotMat.m[2][2] * gz
    );
}