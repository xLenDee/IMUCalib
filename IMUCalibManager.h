#ifndef _IMUCALIBMANAGER_H_
#define _IMUCALIBMANAGER_H_

#include "RTMath.h" 
#include <mutex>
#include <condition_variable>
#include <chrono>
#include <thread>
#include <atomic>
#include <vector>

#define GRAVITY_MSS ((RTFLOAT)9.80665)
const RTFLOAT ACCEL_VAR_LIMIT = 0.015;
const RTFLOAT ACCEL_DT_LIMIT = 0.08;
const RTFLOAT ACCEL_EOFFSET_LIMIT = 0.2;
const RTFLOAT GYRO_E_LIMIT = 0.05;        
const RTFLOAT GYRO_MAG_LIMIT = 0.35;      
const RTFLOAT DIPANGLE_LIMIT = 10.0;

// 环形缓冲区大小
const size_t RING_BUFFER_SIZE = 256; 

typedef struct {
    RTFLOAT m[3][3];
} Matrix3x3;

typedef struct {
    RTFLOAT v[3];
} Vector3;

struct IMUDataPoint {
    double t;
    RTVector3 gyro;
    RTVector3 accel;
};

typedef enum {
    CALI_STA_IDLE           = 0,
    CALI_STA_OBSERVERING    = 1,
    CALI_STA_SAMPLING       = 2,
    CALI_STA_COMPUTING      = 3,
    CALI_STA_SAVING         = 4,
    CALI_STA_WAIT_NEXT      = 5,
    CALI_STA_QUIT           = 6,
    CALI_STA_HANG_UP        = 7,
    CALI_STA_DONE           = 8,
    CALI_STA_ERR            = 9,
    CALI_STA_SAMPLED        = 10,
    CALI_STA_SAMPLE_DONE    = 11,
    CALI_STA_PRECALI        = 12,
    CALI_STA_DONE_AND_RESET = 13,
} CaliState_e;

typedef enum {
    CALI_TYPE_IDLE              = 0,
    CALI_TYPE_GYRO_STATIC       = 0x01, // 新增：陀螺仪静止零偏校准
    CALI_TYPE_ACC_SIX_POINT     = 0x02,
    CALI_TYPE_IMU_ORTH          = 0x03,
    CALI_TYPE_ACCM_SIX_POINT    = 0x04,
    CALI_TYPE_ACCS_SIX_POINT    = 0x05,
    CALI_TYPE_IMUM_ORTH         = 0x06,
    CALI_TYPE_IMUS_ORTH         = 0x07,
    CALI_TYPE_ALL,
} CaliType_e;

typedef enum {
    CALI_STEP_IDLE          = 0x00,
	CALI_STEP_GYRO_STATIC   = 0x02, // 新增：陀螺仪静止校准步骤
    CALI_STEP_IMU_ORTH      = 0x03,
    CALI_STEP_IMU_X_P       = 0x04,
    CALI_STEP_IMU_X_N       = 0x08,
    CALI_STEP_IMU_Y_P       = 0x10,
    CALI_STEP_IMU_Y_N       = 0x20,
    CALI_STEP_IMU_Z_P       = 0x40,
    CALI_STEP_IMU_Z_N       = 0x80,
    CALI_STEP_DATA_PROCESS  = 0x82,
    CALI_STEP_ALL           = 0xFF,
} CaliStep_e;

typedef union {
    struct {
        uint32_t TEMPE_OVERLOAD_ERR     : 1;
        uint32_t ACC_VAR_OVERLOAD_ERR   : 1;
        uint32_t ACC_DT_OVERLOAD_ERR    : 1;
        uint32_t GYRO_E_OVERLOAD_ERR    : 1;
		
        uint32_t PLACE_DIR_ERR          : 1;
        uint32_t DIPANGLE_OVERLOAD_ERR  : 1;
        uint32_t CALI_TIMEOUT_ERR       : 1;
        uint32_t CALIDATA_CHECK_ERR     : 1;
		
        uint32_t CALI_DATA_SAVE_ERR     : 1;
        uint32_t RAM_MALLOC_ERR         : 1;
        uint32_t ECCENTRIC_ERR          : 1;
        uint32_t ELLIP_ERR              : 1;
		
        uint32_t COMPUTE_ERR            : 1;
	}_;
	uint32_t all;
} CaliStaCode_u;

typedef struct {
    CaliType_e caliType;
    CaliStep_e caliStep;
    CaliState_e caliSta;
    uint8_t caliProgress[6];
    CaliStaCode_u caliStaCode;
} CaliStatus_t;

class IMUCalibManager {
public:
    IMUCalibManager();
    ~IMUCalibManager();

    void startThread();
    void stopThread();

    bool startAccelCalib();
    bool startLevelCalib();
    bool startStaticGyroCalib(); // 新增：开机静止陀螺仪校准接口
    bool stopCalib();

    // 写入接口
    void pushData(const IMUDataPoint& data);

    void saveMatrixToFile(const char* filepath, bool isValid);
    bool loadMatrixFromFile(const char* filepath);
    bool loadFinalMatrixFromFile(const char* filepath, Matrix3x3& outAccelScaleMat, Vector3& outAccelBiasVec, Matrix3x3& outGyroRotMat, Vector3& outGyroBiasVec);
    
    CaliStatus_t getCaliStatus();

    // 新增：静态修正工具函数，方便你实时调用
    static void applyIMUCalibration(
        const RTVector3& rawAccel, const RTVector3& rawGyro,
        const Matrix3x3& accelScaleMat, const Vector3& accelBias,
        const Matrix3x3& gyroRotMat, const Vector3& gyroBias,
        RTVector3& correctedAccel, RTVector3& correctedGyro);

private:
    bool resetStatus();
    void threadFunc();
    void processData(const IMUDataPoint& data);
    void update(); 
    
    bool detectVibration(const RTVector3& accel, const RTVector3& gyro);
    bool computeCalibrationMatrix();
    bool solveLinearSystem(RTFLOAT A[6][6], RTFLOAT b[6], RTFLOAT x[6]);

private:
    CaliStatus_t m_caliStatus;
    std::mutex m_statusMutex;

    // 线程控制
    std::thread* m_thread;
    std::atomic<bool> m_running;
    std::atomic<bool> m_isCalibrating;

    // 环形缓冲
    IMUDataPoint m_ringBuffer[RING_BUFFER_SIZE];
    size_t m_pushIdx;
    size_t m_popIdx;
    std::mutex m_dataMutex;

    // 线程休眠锁
    std::mutex m_sleepMutex;
    std::condition_variable m_sleepCV;

    // 算法相关缓存
    static const size_t m_windowSize = 100;
    RTFLOAT m_accelMagHistory[m_windowSize];
    RTFLOAT m_gyroMagHistory[m_windowSize];
    size_t m_historyIdx;
    size_t m_historyCount;
    RTFLOAT m_aSum, m_aSumSq;
    RTFLOAT m_gSum, m_gSumSq;
    RTVector3 m_lastAccel;

    // 校准进度与采集缓冲
    bool m_sideDone[6];
    int m_sideCounts[6]; 
    const int m_targetCounts = 200; 
    const int m_gyroTargetCounts = 1000; // 新增：陀螺仪静止校准需要更多样本以确保稳定性(例如1000Hz下代表1秒)
    
    RTVector3 m_faceSum[6];
    RTVector3 m_faceAvg[6];
    
    RTVector3 m_levelSum;
    RTVector3 m_gyroSum; 
    int m_levelSampleCount;

    // 时间控制
    std::chrono::steady_clock::time_point m_calibrationStartTime;
    std::chrono::steady_clock::time_point m_lastVibrationTime;
    const int m_timeoutSeconds = 240;
    const int m_settleTimeMs = 250;

    // 校准结果
    Matrix3x3 m_calibGain;
    Vector3 m_calibBias;
    Vector3 m_gyroBias; 
    RTFLOAT m_boardRollOffset;
    RTFLOAT m_boardPitchOffset;
    bool m_matrixComputed;
    bool m_calibValid;
};

#endif