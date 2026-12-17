#include "ESP32_i2c_LSM9DS1.h"
#include "MadgwickAHRS.h"
#include "esp_dsp.h"
#include "dsp_platform.h"
#include <string.h>
#include "freertos/FreeRTOS.h"

struct PID {
	float Kp, Ki, Kd;
	float dt_cont;
	float integral;
	float target; // 目標値（セットポイント）
	float i_limit = 15.0f; // 積分項の出力の上限[%]（アンチワインドアップ）。ピッチの台では一定のトルクを打ち消すのに 40% で約7% 使う。20% ではワインドアップした（2026-11-01）
	float i_band = 10.0f * 0.0174533f; // [rad] 誤差がこれ以内のときだけ積分する（大きなずれはP・Dに任せる）。P だけで約8°垂れても積分を始められ、15°で押さえたときは積もらない
	// ゲインに掛ける倍率（スロットルによるゲインの切り替え。Motion_control が毎周期決める）
	float gain_scale = 1.0f;
	// 直近の出力の内訳[%]（記録用）。PIDモード以外では0
	float last_p = 0.0f, last_i = 0.0f, last_d = 0.0f;
	// current: 現在の角度[rad]、rate: その角度の変化率[rad/s]（ジャイロから計算）
	float calculatePID(float current, float rate);
	void reset() { integral = 0.0f; }
	void clearTerms() { last_p = last_i = last_d = 0.0f; }
};

// スロットルによるゲインの切り替え。舵の効き b はスロットルにほぼ比例する（b ∝ T − t_zero、2026-11-01 のロールの台試験）。
// b·Kp・b·Ki・b·Kd を基準のスロットル t_ref のときと同じに保つよう、PID のゲインに
//   s = (t_ref − t_zero) / (T − t_zero)
// を掛ける。設定したゲインは t_ref でのゲインになる。t_ref 以下では s = 1（離陸前などに上げない）
struct GainSchedule {
	uint8_t axis_mask = 3;  // bit0: pitch, bit1: roll, bit2: yaw。0なら切り替えない。初期値はピッチとロール
	float t_ref = 45.0f;    // 基準のスロットル [%]。ゲインの初期値を決めたスロットル
	float t_zero = 7.1f;    // b が0になるスロットル [%]（直線の当てはめ）
	static constexpr float scale_min = 0.2f; // 倍率の下限
	float scale(float throttle) const;
};

// ローターのジャイロ効果の打ち消し。ローターの角運動量 h（上向きが +、上から見て反時計回り）があると、
//   ロールの角加速度に −(h/Jx)·q、ピッチの角加速度に +(h/Jy)·p が出る（p, q: ロール・ピッチの角速度）
// ので、舵の効き b [rad/s^2 / %] で割って逆向きの指令を PID の出力に足す:
//   ロール += h/(Jx·b_roll)·q、ピッチ −= h/(Jy·b_pitch)·p
// h は実機の記録からの推定で 0.035〜0.06。強すぎると逆効果なので 0.03 から試す（2026-12-17）。0 なら何もしない
struct GyroComp {
	float h = 0.0f;                              // 打ち消す強さ [N m s]。保存しないので、電源を入れ直すと 0 に戻る
	static constexpr float h_max = 0.06f;        // 受け付ける上限
	static constexpr float out_max = 10.0f;      // 足す指令の上限 [%]
	static constexpr float Jx = 6.015e-3f;       // ロール・ピッチの慣性 [kg m^2]（CAD）
	static constexpr float Jy = 3.965e-3f;
	// 舵の効き b = slope·(T − t_zero)（手持ちの記録、2026-12-06）。t_min より下のスロットルでは t_min の値を使う
	static constexpr float slope_pitch = 0.0382f;
	static constexpr float slope_roll = 0.0229f;
	static constexpr float t_zero = 7.1f;
	static constexpr float t_min = 45.0f;
	// 足す指令 [%]。rate: ピッチ・ロールの角速度 [rad/s]、out: ピッチ・ロール
	void calc(float throttle, const float *rate, float *out) const;
};
class Motion_control{
	LSM9DS1 imu;
	Madgwick madgwick;
public:
	Motion_control(){
		for (int i = 0; i < 5; i++)
		{
			u(i, 0) = 0.0;	
		}

		float KCsrc[] = {
			0,0,0,0,0,0,
			-2.5303691,-6.3249978,4.4290784,-44.534649,-103.852,1.7407752,
			2.5548081,-6.1235034,0.0396076,42.480473,-101.7184,-0.0407247,
			2.5303691,6.3249978,-4.4290784,44.534649,103.852,-1.7407752,
			-2.5548081,6.1235034,-0.0396076,-42.480473,101.7184,0.0407247,
		};
		KC = dspm::Mat(KCsrc, 5, 6);

		// PIDの出力（列: pitch roll yaw）をサーボ（行: u0=推力（未使用）, u1～u4）に配分する
		float KPIDsrc[] = {
			0,0,0,
			-1, 1, 1,
			-1, -1, 1,
			1, -1, 1,
			1, 1, 1,	
		};
		KPID = dspm::Mat(KPIDsrc, 5, 3);

		// PID制御用のインスタンス
		//{Kp, Ki, Kd, dt_cont, integral, target}
		// 目標の初期値は 0（モニターの目標姿勢の初期値と合わせる。モニターは値を変えたときだけ送る）
		// ゲインの初期値は新しいファンガード・45% の台の試験で決めた値（2026-11-24、ピッチ X2・X3、ロール W5〜W7）
		// ヨーは D だけ（地磁気はモーターで乱れるので角度の P・I は使わない）。符号はマイナスで回転を止める（2026-11-27 確認）。
		// −15 は浮かせた記録 20261128_135412 でヨーの流れが毎秒約 1.5° に収まった値
		pitch_pid = {41.0f, 33.0f, 10.0f, 0.0f, 0.0f, 0.0f};
		roll_pid = {75.0f, 60.0f, 18.0f, 0.0f, 0.0f, 0.0f};
		yaw_pid = {0.0f, 0.0f, -15.0f, 0.0f, 0.0f, 0.0f};
	}

	static constexpr float gravity_c = 9.80665;
	static constexpr float deg2rad = 0.0174533;
	static constexpr float rad2deg = 1.0/deg2rad;
	float dt_imu = 10E-3;
	float dt_cont = 1.0f;

	// 磁気センサはODR 80Hzなので、IMU周期ごとには読まずに間引く
	static constexpr float mag_odr = 80.0f;
	uint16_t mag_div = 1;   // 何回に1回磁気を読むか
	uint16_t mag_count = 0;

	// モーターの磁場で地磁気が大きく乱れる（10%で地磁気そのものより大きい）ので、
	// モーターが回っている間と止めた直後は地磁気を使わず、加速度とジャイロの6軸で推定する
	static constexpr float mag_resume_time = 1.0f; // [s] モーターが止まってからこの時間たったら地磁気を使う
	// 地磁気を姿勢推定に使うか。false なら常に6軸（地磁気は読んでテレメトリで送るだけ）。
	// 2026-12-06: 止めて置いたままでも、地磁気を使うとロールが約6°ずれ、ヨーが約0.8°/s流れた（加速度では水平、20261206_133610）。
	// ヨーは角度を使わない（D項だけ）ので、地磁気は使わない
	static constexpr bool use_mag = false;
	bool motor_running = false;    // 制御タスクが毎周期 setMotorRunning で設定する
	uint32_t mag_resume_count = 0;
	bool mag_in_use = use_mag;     // 直近の推定で地磁気を使ったか（状態の返送用）

	float g_bias[3] = {0};   // ジャイロのバイアス[rad/s]（IMU座標、符号反転後）

	// Madgwickのβ。起動直後は大きくして加速度・磁気の向きに素早く合わせ、その後通常値に戻す
	static constexpr float beta_init = 2.0f;
	static constexpr float beta_run = 0.1f;
	static constexpr float beta_init_time = 1.0f; // [s]
	uint32_t beta_init_count = 0;

	// Madgwick に入れる加速度の1次ローパス。飛行中は振動（std 4〜9 m/s²、ほとんど 40 Hz 以上）が大きく、
	// Madgwick は毎回加速度を正規化して一定の速さで補正するため、平均の向きに落ち着かない（ロールで 3〜7° ずれた）。
	// オフラインの再計算で 2 Hz にすると 0.5〜2.4° に減った（2026-12-06）。a_imu（記録・テレメトリ）はローパス前のまま
	static constexpr float accel_lpf_hz = 2.0f;
	float accel_lpf_alpha = 1.0f;
	float a_lpf[3] = {0};
	bool a_lpf_ready = false;   // false なら次の値でローパスの状態を初期化する

	// 起動時のジャイロバイアス測定
	static constexpr uint16_t gyro_calib_samples = 500;
	static constexpr float gyro_still_std = 1.0f * deg2rad; // これ以上ばらつくと「動いていた」とみなす[rad/s]
	dspm::Mat q = dspm::Mat(4, 1);     // IMU座標の姿勢クォータニオン（BLEで送る）
	dspm::Mat u = dspm::Mat(5, 1);     // 制御出力 u0=推力（未使用）, u1～u4=サーボ[%]
	// ---- 座標 ----
	// IMU座標: LSM9DS1 の軸（加速度・ジャイロは符号を直して右手系にしたもの）
	// 機体座標: 右手系で z が上（立てたとき重力は IMU y = 機体 z に出る）。取り付けは MadgwickAHRS.h の q_mount
	//   機体 x = IMU z（ロールの軸、台の軸）、機体 y = IMU x（ピッチの軸）、機体 z = IMU y（ヨーの軸、上）
	// BLE で送る値: sensor_telem と q は IMU座標、PRY_value は機体座標
	// IMU座標のセンサ値（符号変換・バイアス補正の後）
	dspm::Mat a_imu = dspm::Mat(3, 1); // 加速度[m/s^2]
	dspm::Mat g_imu = dspm::Mat(3, 1); // 角速度[rad/s]
	dspm::Mat m_imu = dspm::Mat(3, 1); // 地磁気[gauss]
	// 機体座標の姿勢角[rad]（pitch = 機体 y まわり、roll = 機体 x まわり、yaw = 機体 z まわりの符号反転）。BLE（PRY_Telem）で送る
	float PRY_value[3] = {0};
	float PRY_offset[3] = {0};  // 初期角度オフセット
	float PRY_rate[3] = {0};    // PRY_value の変化率[rad/s]（ジャイロから計算、LPFなし）。PIDのD項に使う
	dspm::Mat KC, KPID;
	// BLE（Sensor_Telem）で送るセンサ値。IMU座標で符号変換・バイアス補正の後
	// [0..2] 加速度[m/s^2]、[3..5] ジャイロ[rad/s]、[6..8] 地磁気[gauss]
	float sensor_telem[9] = {0};
	PID pitch_pid, roll_pid, yaw_pid;
	GainSchedule gain_sched;
	GyroComp gyro_comp;
	float throttle_pct = 0.0f;  // 制御タスクが毎周期 setThrottle で設定する（ゲインの切り替え用）
	uint8_t ControlMethod = 0; // 0: None, 1: KC, 2: PID
	uint8_t prev_method = 0;   // モードが変わったらPIDの内部状態をリセットする

	// ゲイン・目標値・モードはBLEのタスク（Core 0）から書き換えられ、制御タスク（Core 1）が読む。
	// 書き換えは下のset系関数を通し、calcUの計算中と重ならないようにする
	portMUX_TYPE param_lock = portMUX_INITIALIZER_UNLOCKED;

	void begin(float sampleFreq, float Control_freq, i2c_master_bus_handle_t bus_handle);
    void updateSensorTelem(); // sensor_telem を最新のセンサ値で埋める
    void update();
    void calcU();
	//単位はrad
    void getPRY(float *retbuf);
	void getPRYrate(float *retbuf);
	void getQuaternion(float* retbuf);
	void setPRYtarget(float pitch_target, float roll_target, float yaw_target);
	void setPIDTarget(uint8_t axis, float target);            // axis 0:pitch 1:roll 2:yaw
	void setPIDGain(uint8_t axis, uint8_t type, float value); // type 0:Kp 1:Ki 2:Kd
	void setControlMethod(uint8_t method);
	void setKC(const uint8_t *src, uint16_t first, uint16_t count); // KC.data[first..] にfloatをcount個
	// モニターへの読み戻し用（BLEのタスクから呼ぶ）
	void getPIDGains(float *out);   // pitch, roll, yaw の順に Kp, Ki, Kd（9個）
	void getPIDTargets(float *out); // pitch, roll, yaw の目標値[rad]（3個）
	void getKC(float *out);         // KC を行優先で 5×6 = 30個
	bool calibrateGyroBias(uint16_t samples);
	bool calibrateGyro(); // バイアスを測り直し、姿勢推定を素早く合わせ直す。静止していればtrue
	void gyroImu(float *out);
	void setMotorRunning(bool running) { motor_running = running; }
	void setThrottle(float pct) { throttle_pct = pct; }
	void setGainSchedule(uint8_t axis_mask, float t_ref, float t_zero);
	GainSchedule getGainSchedule();
	bool setGyroComp(float h); // 範囲外なら変えずに false
	float getGyroComp();
};