using System.Collections;
using System.Collections.Generic;
using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Sensors;
using Unity.MLAgents.Actuators;
using Unity.MLAgents.Policies;
using UnityEngine.SceneManagement;
using Unity.VisualScripting;
using System;
using System.IO;
using System.Linq;
using System.Diagnostics;
using TMPro;
using UnityEngine.UI;

[System.Serializable]
public class WheelPair { public GameObject leftWheel; public GameObject rightWheel; }
[System.Serializable]
public class AxleInfo { public List<WheelPair> wheelPairs = new List<WheelPair>(10); }
[System.Serializable]
public class JointPair { public GameObject yawJoint; public GameObject pitchJoint; }
[System.Serializable]
public class JointInfo { public List<JointPair> jointPairs = new List<JointPair>(9); }
[System.Serializable]
public class InitialTransformInfo { public Vector3 position; public Vector3 eulerAngles; }

public class NoiseSnakeRobotAgentTenBodies : Agent
{
    [Header("UI Display")]
    [Tooltip("ゴール回数を表示するTextコンポーネント")]
    public TextMeshProUGUI goalCountText;
    [Tooltip("失敗（落下）回数を表示するTextコンポーネント")]
    public TextMeshProUGUI fallCountText;
    [Tooltip("現在のステージ番号を表示するTextコンポーネント")]
    public TextMeshProUGUI stageNumberText;

    private float prevDistanceToGoal;
    private float prevPositionZ;
    private Vector3 prevPosition;

    // UIのカウント用（staticにして実行中リセットされないようにする）
    private static int uiGoalCount = 0;
    private static int uiFallCount = 0;
    private static int previousStageNumber = 1; // ステージ変更を検知するための変数
    private static int uiCurrentStageEpisodeCount = 0; // 現在のステージでのエピソード回数

    // ▼▼▼ ここから追加 ▼▼▼
    [Header("Curriculum Objects")]
    [Tooltip("ステージに応じて表示/非表示を切り替えるStairオブジェクト")]
    public GameObject stairObject;
    [Tooltip("Stairの天面に配置するトリガー")]
    public GameObject stairTopObject;
    [Tooltip("Stairを越えた先に配置するトリガー")]
    public GameObject afterStairObject;
    // ▲▲▲ ここまで追加 ▲▲▲

    public GameObject goal;
    public GameObject agentCamera;
    public RayPerceptionSensorComponent3D raySensor;

    [SerializeField] public GameObject[] imus = new GameObject[10];
    private Rigidbody[] rBodies = new Rigidbody[10];

    public List<AxleInfo> axleInfos;
    public List<JointInfo> jointInfos;
    public GameObject lastBody;

    public float maxMotorTorque = 7f;
    public float maxJointTorque = 8.4f;

    public float pitchSpring = 1800f;
    public float pitchDamper = 120f;
    public float pitchMaxDegPermin = 60f;
    public float pitchMinLimitDeg = -113f;
    public float pitchMaxLimitDeg = 113f;

    public float yawSpring = 3200f;
    public float yawDamper = 320f;
    public float yawMaxDegPermin = 45f;
    public float yawMinLimitDeg = -65f;
    public float yawMaxLimitDeg = 65f;

    [SerializeField] private int[] pitchSign = new int[9] { +1, +1, +1, +1, +1, +1, +1, +1, +1 };

    private int goalFlg = 0;
    private int fallFlg = 0;
    private int timeUpFlg = 1;
    private bool episodeShouldEnd = false;


    private float[] pitchCommandDeg = new float[9];
    private float[] yawCommandDeg = new float[9];

    [SerializeField] private float pitchRaiseMaxDeg = 30f;
    // AIがシーケンスを1ステップだけ進めるように、前回のAIのアクションを記憶しておく変数です。
    //private int lastPitchAction = 0;
    [SerializeField] private float pitchRaiseInterval = 1.0f;
    private bool raiseSequenceActive = false;
    private int raiseSequenceIndex = 0;
    private float raiseSequenceTimer = 0f;

    // ▼▼▼ 新しく追加した変数 ▼▼▼
    [Header("Yaw Shift Control")]
    [Tooltip("各ヨー軸ジョイントが追従するまでの遅延時間（秒）")]
    public float yawFollowDelay = 1.0f;

    private List<float> yawHistory = new List<float>();
    private int delayStepsPerJoint;
    private int requiredHistorySize;
    // ▲▲▲▲▲

    // ▼▼▼ ここから復活＆変更 ▼▼▼
    // AIにピッチ関節をシフト制御で動かさせるために、関連する変数を再度追加します。
    [Header("Pitch Shift Control")]
    [Tooltip("各ピッチ軸ジョイントが追従するまでの遅延時間（秒）")]
    public float pitchFollowDelay = 0.5f; // デフォルト値を少し短く調整しました

    private List<float> pitchTargetHistory = new List<float>();
    private int delayStepsPerJointPitch;
    private int requiredHistorySizePitch;

    private bool gPressedLatch = false;
    private bool tPressedLatch = false;

    public static int stageNumber = 1;

    [Header("Straightening Assist")]
    [Tooltip("直進補正の強さ(Pゲイン)")]
    public float straighteningGain = 0.5f;

    int actionStepCount = 0;
    int goalCountTrain = 0;

    [SerializeField] private float sensorMaxDistance = 3.0f;      // Ray Length相当。画像では3
    [SerializeField] private int sensorRaysPerSide = 3;           // 左右に何本ずつ撃つか（計 2*sensorRaysPerSide+1 本）
    [SerializeField] private float sensorFanAngleDeg = 10f;       // 扇角（±10度）
    [SerializeField] private float sensorStartVerticalOffset = 0.02f; // ヘッドから少し持ち上げて発射
    [SerializeField] private float sensorOriginForwardOffset = 0.05f; // ヘッドから少し前に出して発射（段差に近づける）

    public int episodeCount1;
    public int episodeCount2;
    public int episodeCountAll = 0;
    int goalCountEval = 0;
    int[] collisionCount = new int[100];
    int collisionCountLog = 0;
    int fallCount = 0;
    bool evalFlg = true;
    float episodeReward = 0.0f;
    DecisionRequester DecisionRequesterScript;

    float episodeRewardMean100;
    float goalReward1 = 0.9f;
    float goalReward2 = 100.0f;
    float goalReward3 = 0.0f;
    float collisionReward = 0.0f;
    float fallReward = -1.0f;

    private InitialTransformInfo[] yawJointInitialTransforms = new InitialTransformInfo[9];
    private InitialTransformInfo[] pitchJointInitialTransforms = new InitialTransformInfo[9];
    private InitialTransformInfo[] leftWheelInitialTransforms = new InitialTransformInfo[10];
    private InitialTransformInfo[] rightWheelInitialTransforms = new InitialTransformInfo[10];
    private InitialTransformInfo lastBodyInitialTransform;

    private float distanceSlowDown = 1.0f;
    private float penFastNear = -0.003f;
    private float stopDistance = 0.10f;
    private float stopSpeedThreshold = 0.03f;
    private float rwdStop = 0.005f;
    private float liftTargetDeg = 20f;
    private float liftBand = 20f;
    private float rwdLift = 3.0f;
    private float penBack = -0.01f;
    private float rwdTop = 0.3f;
    private float rwdAfter = 0.5f;

    private float rwdPitchMaintain = 0.006f;
    private float supportHeightMargin = 0.05f;
    private float supportMaxAngRate = 0.35f;
    private float supportMinForward = 0.05f;
    private float rwdSupportAdvance = 1.0f;

    private bool headOnTop = false;
    private float headTopHoldTimer = 0f;

    private bool headAfterStair = false;

    public enum SequenceMode { Inactive, Raising, Lowering }
    private SequenceMode currentSequenceMode = SequenceMode.Inactive;

    private int sequenceIndex = 0;

    [SerializeField] private float pitchLowerMaxDeg = -90f;

    private bool hPressedLatch = false;

    private ConfigurableJoint[] pitchConfigurableJoints = new ConfigurableJoint[9];

    private float previousDistanceToGoal;

    private float GetStairHeight()
    {
        var stair = GameObject.FindWithTag("Stair");
        return stair != null ? stair.transform.localScale.y : 0.0f;
    }

    public override void Initialize()
    {
        // ▼▼▼ ここから追加 ▼▼▼
        // シフト制御用のパラメータを計算します。
        // Time.fixedDeltaTime は物理演算の1ステップの時間です。
        // これを使って、指定した遅延時間が何ステップ分に相当するかを計算します。
        delayStepsPerJoint = Mathf.RoundToInt(yawFollowDelay / Time.fixedDeltaTime);

        // 必要な履歴リストのサイズを計算します。
        // (ジョイント数 - 1) * 1関節あたりの遅延ステップ数 + 1
        int numberOfYawJoints = jointInfos[0].jointPairs.Count;
        requiredHistorySize = (numberOfYawJoints - 1) * delayStepsPerJoint + 1;
        // ▲▲▲ ここまで追加 ▲▲▲

        for (int i = 0; i < 9; i++)
        {
            rBodies[i] = jointInfos[0].jointPairs[i].yawJoint.GetComponent<Rigidbody>();

            yawJointInitialTransforms[i] = new InitialTransformInfo
            {
                position = jointInfos[0].jointPairs[i].yawJoint.transform.position,
                eulerAngles = jointInfos[0].jointPairs[i].yawJoint.transform.eulerAngles
            };

            pitchJointInitialTransforms[i] = new InitialTransformInfo
            {
                position = jointInfos[0].jointPairs[i].pitchJoint.transform.position,
                eulerAngles = jointInfos[0].jointPairs[i].pitchJoint.transform.eulerAngles
            };

            pitchConfigurableJoints[i] = jointInfos[0].jointPairs[i].pitchJoint.GetComponent<ConfigurableJoint>();
        }

        rBodies[9] = lastBody.GetComponent<Rigidbody>();
        lastBodyInitialTransform = new InitialTransformInfo
        {
            position = lastBody.transform.position,
            eulerAngles = lastBody.transform.eulerAngles
        };

        for (int i = 0; i < 10; i++)
        {
            if (i < axleInfos[0].wheelPairs.Count)
            {
                leftWheelInitialTransforms[i] = new InitialTransformInfo
                {
                    position = axleInfos[0].wheelPairs[i].leftWheel.transform.position,
                    eulerAngles = axleInfos[0].wheelPairs[i].leftWheel.transform.eulerAngles
                };

                rightWheelInitialTransforms[i] = new InitialTransformInfo
                {
                    position = axleInfos[0].wheelPairs[i].rightWheel.transform.position,
                    eulerAngles = axleInfos[0].wheelPairs[i].rightWheel.transform.eulerAngles
                };
            }
        }

        if (raySensor == null) raySensor = GetComponent<RayPerceptionSensorComponent3D>();
    }

    public override void OnEpisodeBegin()
    {
        // --- 1. 既存の：前エピソードの結果をログに記録 ---
        UnityEngine.Debug.Log($"エピソード開始 (ステージ: {stageNumber})");
        Logger();
        ReadLatest100Logs();

        // ▼▼▼ ここからが追加するコードです ▼▼▼

        // 1. ステージが変更されたかチェック
        // (stageNumber はYAMLから読み込まれた「現在の」番号)
        // (previousStageNumber は「前回」のエピソードの番号)
        if (stageNumber != previousStageNumber)
        {
            // ステージが変わった場合の処理
            UnityEngine.Debug.Log($"ステージが {previousStageNumber} から {stageNumber} に変更されました。");
            UnityEngine.Debug.Log("UIカウント（ゴール, 落下）とステージエピソードカウントをリセットします。");

            // UIのゴールカウントと失敗カウントをリセット
            uiGoalCount = 0;
            uiFallCount = 0;

            // ステージごとのエピソード回数をリセット
            uiCurrentStageEpisodeCount = 0;

            // 現在のステージ番号を「前回のステージ」として記憶し、次回のチェックに備える
            previousStageNumber = stageNumber;
        }

        // 2. 現在のステージでのエピソード回数を1増やす
        // (この変数は Logger() の中で timeUpFlg の判定に使われています)
        uiCurrentStageEpisodeCount++;

        // ▲▲▲ 追加するコードはここまでです ▲▲▲

        if (episodeCountAll > 0)
        {
            // もし timeUpFlg が 1 のまま (＝ゴールも落下もしなかった) なら
            if (timeUpFlg == 1)
            {
                uiFallCount++; // Fallカウントとして加算する
            }
        }

        // ▼▼▼ 既存の：【重要】変数のリセット処理 ▼▼▼
        // (追加したチェック処理の「後」で、フラグをリセットします)
        episodeReward = 0.0f;
        actionStepCount = 0;
        goalFlg = 0;
        fallFlg = 0;
        timeUpFlg = 1; // 【今】のエピソードのために 1 にリセット
        episodeShouldEnd = false;

        headOnTop = false;
        headAfterStair = false;

        collisionCountLog = 0;

        // ▼▼▼ 既存の：UI表示を更新 ▼▼▼
        // (ここでUIを更新すれば、時間切れのカウントが反映されます)
        if (goalCountText != null) goalCountText.text = $"Goals: {uiGoalCount}";
        if (fallCountText != null) fallCountText.text = $"Fails: {uiFallCount}";

        // --- 5. 既存の：カリキュラム（ステージ番号）の取得 ---
        bool isEditorTestMode = Application.isEditor && !Academy.Instance.IsCommunicatorOn;

        if (!isEditorTestMode)
        {
            var envParameters = Academy.Instance.EnvironmentParameters;
            float stageValueFromYaml = envParameters.GetWithDefault("stage_number", 1.0f);
            int targetStage = Mathf.RoundToInt(stageValueFromYaml);

            // (MAX_STAGE_NUMBERはご自身のC#コードに合わせてください)
            const int MAX_STAGE_NUMBER = 11;
            if (targetStage > MAX_STAGE_NUMBER)
            {
                UnityEngine.Debug.Log("全てのカリキュラムが完了しました。アプリケーションを終了します。");
#if UNITY_STANDALONE_LINUX
                Process process = new Process();
                process.StartInfo.FileName = "/bin/bash";
                process.StartInfo.Arguments = "stop_snake_robot.sh";
                process.StartInfo.UseShellExecute = true; 
                process.Start();
                process.WaitForExit();
#endif
                Application.Quit();
                return;
            }

            // シーンロードは行わず、ステージ番号だけ更新
            stageNumber = targetStage;
        }
        else
        {
            // 既存のエディタテストモードのロジック
            string currentSceneName = SceneManager.GetActiveScene().name;
            string stageNumStr = new string(currentSceneName.Where(char.IsDigit).ToArray());
            if (int.TryParse(stageNumStr, out int currentStage)) { stageNumber = currentStage; }
            UnityEngine.Debug.Log($"【エディタテストモード】ステージ移動をスキップします。現在のステージ: {stageNumber}");
        }

        // --- (ここからは以前の修正が反映された既存コード) ---

        // 既存のヨー軸履歴リセット
        yawHistory.Clear();
        for (int i = 0; i < requiredHistorySize; i++)
        {
            yawHistory.Add(0f);
        }

        // 既存のシーケンスリセット
        currentSequenceMode = SequenceMode.Inactive;
        sequenceIndex = 0;

        // ▼▼▼ 6. 既存の：Stage番号に基づいてStairを制御 ▼▼▼
        // (stairObject等は public変数としてInspectorで設定済みと仮定)
        if (stairObject == null || stairTopObject == null || afterStairObject == null)
        {
            UnityEngine.Debug.LogWarning("[Curriculum] 'StairObject', 'StairTopObject', 'AfterStairObject' がインスペクターで設定されていません。");
        }
        else
        {
            float targetHeight = 0f;
            bool active = true;

            // ★★★ 既存の switch (stageNumber) ブロック ★★★
            // (デモ収録用のランダム化コードはコメントアウトされていること)ここでランダムか順番か
            //stageNumber = UnityEngine.Random.Range(1, 7);
            stageNumber = 2; // ← 試したいステージ番号を直接入力！

            switch (stageNumber)
            {
                case 1: // Lesson 1: 平地
                    targetHeight = 0.1f;
                    active = false;
                    UnityEngine.Debug.Log($"[Curriculum] Stage {stageNumber}: 平地 (Stairを無効化)");
                    break;

                case 2: // Lesson 2: 0.1m 固定
                    targetHeight = 0.1f;
                    active = true;
                    UnityEngine.Debug.Log($"[Curriculum] Stage {stageNumber}: Stair height set to: 0.1m");
                    break;

                case 3: // Lesson 3: 0.2m 固定
                    targetHeight = 0.2f;
                    active = true;
                    UnityEngine.Debug.Log($"[Curriculum] Stage {stageNumber}: Stair height set to: 0.2m");
                    break;

                case 4: // Lesson 4: 0.3m 固定
                    targetHeight = 0.3f;
                    active = true;
                    UnityEngine.Debug.Log($"[Curriculum] Stage {stageNumber}: Stair height set to: 0.3m");
                    break;

                case 5: // Lesson 5: 0.4m 固定
                    targetHeight = 0.4f;
                    active = true;
                    UnityEngine.Debug.Log($"[Curriculum] Stage {stageNumber}: Stair height set to: 0.4m");
                    break;

                case 6: // Lesson 6: 0.5m 固定
                    targetHeight = 0.5f;
                    active = true;
                    UnityEngine.Debug.Log($"[Curriculum] Stage {stageNumber}: Stair height set to: 0.5m");
                    break;

                default: // それ以外 (Stage 1 と同じ扱い)
                    targetHeight = 0.1f;
                    active = false;
                    UnityEngine.Debug.Log($"[Curriculum] Stage {stageNumber} (default): 平地 (Stairを無効化)");
                    break;
            }

            if (stageNumberText != null) stageNumberText.text = $"Stage: {stageNumber}";

            // 既存のオブジェクトアクティブ化
            stairObject.SetActive(active);
            stairTopObject.SetActive(active);
            afterStairObject.SetActive(active);

            // 既存の高さ・位置調整
            if (active)
            {
                // Stair本体（壁）
                Vector3 currentScale = stairObject.transform.localScale;
                stairObject.transform.localScale = new Vector3(currentScale.x, targetHeight, currentScale.z);
                Vector3 currentPosition = stairObject.transform.position;
                stairObject.transform.position = new Vector3(currentPosition.x, targetHeight / 2.0f, currentPosition.z);

                // StairTop (Stairの天面に置くトリガー)
                Vector3 topPos = stairTopObject.transform.position;
                stairTopObject.transform.position = new Vector3(topPos.x, targetHeight, topPos.z);

                // AfterStair (Stairを乗り越えた後のトリガー)
                Vector3 afterPos = afterStairObject.transform.position;
                float stairDepth = stairObject.transform.localScale.z;
                float afterStairDepth = afterStairObject.transform.localScale.z;

                afterStairObject.transform.position = new Vector3(
                    afterPos.x,
                    targetHeight, // StairTopと同じ高さ
                    stairObject.transform.position.z + (stairDepth / 2.0f) + (afterStairDepth / 2.0f) + 0.05f
                );
            }
        }

        // ▼▼▼ 既存のロボットリセット処理 ▼▼▼
        ResetRobotToInitialPosition();

        previousDistanceToGoal = Vector3.Distance(rBodies[0].transform.position, goal.transform.position);

        var tr = GetComponent<TrailRenderer>();
        if (tr != null) tr.Clear();

        GameObject[] rubbles = GameObject.FindGameObjectsWithTag("Rubble");
        foreach (GameObject rubble in rubbles)
        {
            rubble.transform.position = new Vector3(UnityEngine.Random.value * 2.7f - 1.375f, rubble.transform.localScale.y / 2.0f, UnityEngine.Random.value * 3.0f + 1.0f);
        }

        DecisionRequesterScript = GetComponent<DecisionRequester>();

        foreach (var axle in axleInfos)
        {
            for (int i = 0; i < axle.wheelPairs.Count; i++)
            {
                axle.wheelPairs[i].leftWheel.GetComponent<Rigidbody>().maxAngularVelocity = 100f;
                axle.wheelPairs[i].rightWheel.GetComponent<Rigidbody>().maxAngularVelocity = 100f;
            }
        }

        raiseSequenceActive = false;
        raiseSequenceIndex = 0;
        raiseSequenceTimer = 0f;

        // ▼▼▼ ここから追加 ▼▼▼
        // 報酬計算で使う「前回の位置」を、現在（初期）位置でリセットする
        if (rBodies[0] != null)
        {
            prevPosition = rBodies[0].transform.position;
        }
        // ▲▲▲ ここまで追加 ▲▲▲
    }

    public override void CollectObservations(VectorSensor sensor)
    {
        sensor.AddObservation(goal.transform.position.x);
        sensor.AddObservation(goal.transform.position.y);
        sensor.AddObservation(goal.transform.position.z);
        sensor.AddObservation(agentCamera.transform.position.x);
        sensor.AddObservation(agentCamera.transform.position.y);
        sensor.AddObservation(agentCamera.transform.position.z);
        sensor.AddObservation((int)currentSequenceMode);  // 0=停止, 1=上げ, 2=下げ
        sensor.AddObservation(sequenceIndex / 8.0f);      // 今どのジョイントを指示しているか（0〜1に正規化

        for (int i = 0; i < 10; i++)
        {
            sensor.AddObservation(rBodies[i].velocity.x);
            sensor.AddObservation(rBodies[i].velocity.y);
            sensor.AddObservation(rBodies[i].velocity.z);
        }

        for (int i = 0; i < 10; i++)
        {
            sensor.AddObservation(AngleTranslate(imus[i].transform.eulerAngles.x));
            sensor.AddObservation(AngleTranslate(imus[i].transform.eulerAngles.y));
            sensor.AddObservation(AngleTranslate(imus[i].transform.eulerAngles.z));
        }

        GameObject stair = GameObject.FindWithTag("Stair");
        if (stair != null)
        {
            // 壁が見つかったら、その高さを観測情報に加える
            sensor.AddObservation(stair.transform.localScale.y);
        }
        else
        {
            sensor.AddObservation(0f);
        }

        // ここまでは既存の観測 --------------------------

        // ▼▼▼ ここから追加：Yawジョイント角度を観測に追加 ▼▼▼
        for (int i = 0; i < 9; i++)
        {
            var yawJoint = jointInfos[0].jointPairs[i].yawJoint.GetComponent<HingeJoint>();
            if (yawJoint != null)
            {
                float yawAngle = yawJoint.angle; // -65〜+65 の範囲
                sensor.AddObservation(yawAngle / 60f); // 正規化
            }
        }

        // ▼▼▼ ここから追加：ピッチジョイント角度を観測に追加 ▼▼▼
        for (int i = 0; i < 9; i++)
        {
            var pitchJoint = pitchConfigurableJoints[i];
            if (pitchJoint != null)
            {
                float pitchAngle = AngleTranslate(pitchJoint.transform.localEulerAngles.x);
                sensor.AddObservation(pitchAngle / 90f);  // -1〜1に正規化
            }
        }
        // ▲▲▲ ここまで追加 ▲▲▲

        // ▼▼▼ ここからが最重要の追加箇所です ▼▼▼
        sensor.AddObservation((int)currentSequenceMode);
        sensor.AddObservation((float)sequenceIndex / 8.0f);
        // ▲▲▲ ここまで追加 ▲▲▲
    }

    void Update()
    {
        if (Input.GetKeyDown(KeyCode.G)) gPressedLatch = true;
        if (Input.GetKeyDown(KeyCode.T)) tPressedLatch = true;
        if (Input.GetKeyDown(KeyCode.H)) hPressedLatch = true;
    }

    public override void OnActionReceived(ActionBuffers actionBuffers)
    {
        actionStepCount += 1;
        Vector3 headVelocity = rBodies[0].velocity;

        // Part 1: ホイールの制御 (変更なし)
        int commonWheelAction = actionBuffers.DiscreteActions[0];
        float motor = 0f;
        if (commonWheelAction == 1) motor = maxMotorTorque;
        else if (commonWheelAction == 2) motor = -maxMotorTorque;

        for (int i = 0; i < 10; i++)
        {
            var lw = axleInfos[0].wheelPairs[i].leftWheel;
            var lwRb = lw.GetComponent<Rigidbody>();
            if (Physics.Raycast(lw.transform.position, -lw.transform.up, 0.15f))
            {
                if (lwRb != null) lwRb.AddTorque(lw.transform.right * motor);
            }

            var rw = axleInfos[0].wheelPairs[i].rightWheel;
            var rwRb = rw.GetComponent<Rigidbody>();
            if (Physics.Raycast(rw.transform.position, -rw.transform.up, 0.15f))
            {
                if (rwRb != null) rwRb.AddTorque(rw.transform.right * motor);
            }
        }

        // Part 2: ヨー（左右）ジョイントの制御 (先頭のみ)
        int firstYawAction = actionBuffers.DiscreteActions[1];
        float dYaw = (yawMaxDegPermin * 360.0f / 60.0f) * Time.fixedDeltaTime;

        if (firstYawAction == 1) yawCommandDeg[0] -= dYaw; // 左へ
        else if (firstYawAction == 2) yawCommandDeg[0] += dYaw; // 右へ
        else yawCommandDeg[0] = Mathf.MoveTowards(yawCommandDeg[0], 0f, dYaw); // まっすぐに戻す

        yawCommandDeg[0] = Mathf.Clamp(yawCommandDeg[0], yawMinLimitDeg, yawMaxLimitDeg);

        for (int i = 1; i < 9; i++)
        {
            yawCommandDeg[i] = Mathf.MoveTowards(yawCommandDeg[i], 0f, dYaw);
        }

        for (int i = 0; i < 9; i++)
        {
            var yawHinge = jointInfos[0].jointPairs[i].yawJoint.GetComponent<HingeJoint>();
            if (yawHinge != null)
            {
                var js = yawHinge.spring;
                js.spring = yawSpring;
                js.damper = yawDamper;
                js.targetPosition = yawCommandDeg[i];
                yawHinge.spring = js;
                yawHinge.useSpring = true;

                yawHinge.useLimits = true;
                var lim = yawHinge.limits;
                lim.min = yawMinLimitDeg;
                lim.max = yawMaxLimitDeg;
                yawHinge.limits = lim;
            }
        }

        // Part 3: ピッチ（上下）ジョイントの制御
        var behaviorParameters = GetComponent<BehaviorParameters>();
        if (behaviorParameters.BehaviorType == BehaviorType.HeuristicOnly)
        {
            for (int i = 0; i < 9; i++)
            {
                var pitchJoint = pitchConfigurableJoints[i];
                if (pitchJoint != null)
                {
                    float dPitch = (pitchMaxDegPermin * 360.0f / 60.0f) * Time.fixedDeltaTime;
                    float targetAngle = 0f;

                    switch (currentSequenceMode)
                    {
                        case SequenceMode.Raising:
                            if (i == sequenceIndex)
                            {
                                targetAngle = pitchRaiseMaxDeg * pitchSign[i];
                            }
                            break;
                        case SequenceMode.Lowering:
                            if (i == sequenceIndex)
                            {
                                targetAngle = pitchLowerMaxDeg * pitchSign[i];
                            }
                            break;
                    }

                    pitchCommandDeg[i] = Mathf.MoveTowards(pitchCommandDeg[i], targetAngle, dPitch);
                    pitchCommandDeg[i] = Mathf.Clamp(pitchCommandDeg[i], pitchMinLimitDeg, pitchMaxLimitDeg);
                    pitchJoint.targetRotation = Quaternion.AngleAxis(pitchCommandDeg[i], Vector3.right);
                }
            }
        }
        else // AIが操作する時 (Defaultモード)
        {
            // ==== 新しい行動定義 ====
            int pitchMode = actionBuffers.DiscreteActions[2];   // 0:Stop, 1:Raise, 2:Lower
            int targetJoint = actionBuffers.DiscreteActions[3]; // 0〜8 のピッチ関節番号

            switch (pitchMode)
            {
                case 1: // 上げる
                    currentSequenceMode = SequenceMode.Raising;
                    sequenceIndex = targetJoint;
                    break;

                case 2: // 下げる
                    currentSequenceMode = SequenceMode.Lowering;
                    sequenceIndex = targetJoint;
                    break;

                default:
                    currentSequenceMode = SequenceMode.Inactive;
                    break;
            }

            // ==== ピッチ関節の回転反映 ====
            for (int i = 0; i < 9; i++)
            {
                var pitchJoint = pitchConfigurableJoints[i];
                if (pitchJoint != null)
                {
                    float dPitch = (pitchMaxDegPermin * 360.0f / 60.0f) * Time.fixedDeltaTime;
                    float targetAngle = 0f;

                    if (i == sequenceIndex)
                    {
                        if (currentSequenceMode == SequenceMode.Raising)
                            targetAngle = pitchRaiseMaxDeg * pitchSign[i];
                        else if (currentSequenceMode == SequenceMode.Lowering)
                            targetAngle = pitchLowerMaxDeg * pitchSign[i];
                    }

                    pitchCommandDeg[i] = Mathf.MoveTowards(pitchCommandDeg[i], targetAngle, dPitch);
                    pitchCommandDeg[i] = Mathf.Clamp(pitchCommandDeg[i], pitchMinLimitDeg, pitchMaxLimitDeg);
                    pitchJoint.targetRotation = Quaternion.AngleAxis(pitchCommandDeg[i], Vector3.right);
                }
            }
        }

        // Part 4: 報酬やエピソード終了判定などのロジック
        bool rubbleDetected = false;
        float minDistance = float.MaxValue;
        GameObject hitObject = null;

        // ====== Stair 検出（報酬・ログ用） ======
        rubbleDetected = false;
        minDistance = float.MaxValue;
        hitObject = null;

        Vector3 headPos = rBodies[0].transform.position;
        Vector3 originBase = headPos + transform.forward * sensorOriginForwardOffset + Vector3.up * sensorStartVerticalOffset;
        Vector3 forward = transform.forward;

        int raysPerSide = Mathf.Max(0, sensorRaysPerSide);
        for (int i = -raysPerSide; i <= raysPerSide; i++)
        {
            float t = (raysPerSide == 0) ? 0f : (i / (float)raysPerSide);
            float yawDeg = t * sensorFanAngleDeg;
            Quaternion q = Quaternion.AngleAxis(yawDeg, Vector3.up);
            Vector3 dir = q * forward;

            if (Physics.Raycast(originBase, dir, out RaycastHit hit, sensorMaxDistance))
            {
                if (hit.collider != null && hit.collider.CompareTag("Stair"))
                {
                    rubbleDetected = true;
                    if (hit.distance < minDistance)
                    {
                        minDistance = hit.distance;
                        hitObject = hit.collider.gameObject;
                    }
                }
            }
        }

        if (rubbleDetected && hitObject != null)
        {
            UnityEngine.Debug.Log($"[Sensor] Stair 距離: {minDistance:F2} m ({hitObject.name})");
        }

        // ====== シンプル3報酬構成（前進・登り・登頂）【報酬スケール調整版】 ======

        // --- 基本変数 ---
        float fwd = Vector3.Dot(rBodies[0].velocity, transform.forward);
        float currentHeadY = rBodies[0].transform.position.y;
        float deltaHeight = currentHeadY - prevPosition.y;
        float stairTopY = GetStairHeight();
        float headY = rBodies[0].transform.position.y;
        float heightGap = Mathf.Abs(stairTopY - headY);

        // --- ① ゴール方向前進報酬 ---
        // 前方への速度に比例。速度が大きいほど加点。後退はペナルティなし。
        Vector3 directionToGoal = (goal.transform.position - rBodies[0].transform.position).normalized;
        float velocityTowardsGoal = Vector3.Dot(rBodies[0].velocity, directionToGoal);
        if (velocityTowardsGoal > 0f)
        {
            AddReward(velocityTowardsGoal * 0.05f); // ← 以前より5倍程度強化
        }

        // --- 改良版：頭を下げて上に乗る報酬（条件緩和版） ---
        {
            float stairTopY2 = GetStairHeight();
            float headY2 = rBodies[0].transform.position.y;
            float heightGap2 = Mathf.Abs(stairTopY2 - headY2);
            float fwd2 = Vector3.Dot(rBodies[0].velocity, transform.forward);
            var headJoint = pitchConfigurableJoints[0];

            if (headJoint != null)
            {
                float headAng = AngleTranslate(headJoint.transform.localEulerAngles.x);

                // デバッグ出力
                UnityEngine.Debug.Log($"[Debug] Lowering check2 | rubble={rubbleDetected}, mode={currentSequenceMode}, gap={heightGap2:F3}, fwd={fwd2:F3}, headAng={headAng:F1}");

                // 条件を緩和：段差上に近く、頭が下げ方向であればOK
                if (heightGap2 < 0.10f && headAng < -45f)
                {
                    // 下げ角が深いほど報酬を大きく
                    float loweringFactor = Mathf.Clamp01((-headAng - 45f) / 45f);
                    float loweringReward = 0.01f * loweringFactor;
                    AddReward(loweringReward);
                    UnityEngine.Debug.Log($"[Reward] Lowering Reward +{loweringReward:F3} (headAng={headAng:F1}, gap={heightGap2:F2})");
                }
            }
        }

        // --- ③ 登頂報酬（StairTop上に頭が乗った瞬間に1回だけ） ---
        if (!headOnTop)
        {
            float stairTopY_local = GetStairHeight();
            float headY_local = rBodies[0].transform.position.y;
            float heightGap_local = Mathf.Abs(stairTopY_local - headY_local);
            float fwd_local = Vector3.Dot(rBodies[0].velocity, transform.forward);

            var headJoint = pitchConfigurableJoints[0];
            if (headJoint != null)
            {
                float headAng = AngleTranslate(headJoint.transform.localEulerAngles.x);

                // 条件：
                // ① 高さがStairTop ±3cm以内
                // ② 前進している
                // ③ 頭を下げつつ上に乗る
                if (heightGap_local < 0.03f && fwd_local > 0.01f && headAng < 10f)
                {
                    AddReward(8.0f); // ← 50から8に変更
                    headOnTop = true;
                    UnityEngine.Debug.Log("[Reward] Successful Climb Over (+8.0)");
                }
            }
        }

        // --- ④ 停止ペナルティ（新規追加） ---
        // 全体が動かない時間を減らすため、低速状態を微ペナルティ化。
        float speed = rBodies[0].velocity.magnitude;
        if (speed < 0.02f)
        {
            AddReward(-0.001f); // ← わずかに減点（静止防止）
        }

        // --- 更新 ---
        prevPosition = rBodies[0].transform.position;

        // ====== 落下・転倒ペナルティ（修正版） ======
        int fallenCount = 0;
        for (int i = 0; i < 10; i++)
        {
            // 各ボディのIMUが床（Y=0）より下にあるかチェック
            if (imus[i].transform.position.y < -0.05f)
                fallenCount++;
        }

        // 7体以上が下に落ちていたら「転倒」とみなす
        bool allFallen = (fallenCount >= 7);

        if (allFallen)
        {
            if (fallFlg == 1) return; // 二重判定防止
            fallFlg = 1;
            timeUpFlg = 0;
            fallCount += 1;

            episodeReward += fallReward;
            AddReward(fallReward);

            if (uiCurrentStageEpisodeCount <= 100)
            {
                uiFallCount++;
                if (fallCountText != null)
                    fallCountText.text = $"Fails: {uiFallCount}";
            }

            //UnityEngine.Debug.LogWarning("[Fall] Robot fell off stage or overturned.");
            EndEpisode();
            return;
        }

        // === デバッグ用：ヒュースティック操作時に報酬合計を表示 ===
        if (GetComponent<BehaviorParameters>().BehaviorType == BehaviorType.HeuristicOnly)
        {
            UnityEngine.Debug.Log($"[Reward Debug] Step {actionStepCount}, Total Reward: {GetCumulativeReward():F3}");
        }

        // Timeout検出（既存を維持）
        if (!episodeShouldEnd)
        {
            int decisionPeriod = (DecisionRequesterScript != null) ? DecisionRequesterScript.DecisionPeriod : 1;
            int elapsedSteps = actionStepCount * Mathf.Max(1, decisionPeriod);
            if (elapsedSteps >= MaxStep)
            {
                timeUpFlg = 1;
                uiFallCount++;
                episodeShouldEnd = true;
                UnityEngine.Debug.Log("[Timeout] Episode ended by time limit. Counted as Fail.");
            }
        }
    }

    public void CollisionCheckerBody(Collision collision)
    {
        if (collision.gameObject.name.Contains("Cube"))
        {
            collisionCountLog += 1;
            collisionCount[episodeCount2 - (episodeCount1 + 1)] += 1;
            UnityEngine.Debug.LogWarning("Collision!!");
        }
    }

    // ▼▼▼ このメソッドを丸ごと追加 ▼▼▼
    void FixedUpdate()
    {
        // 物理演算の最後にチェック
        if (episodeShouldEnd)
        {
            // 複数の呼び出しを防ぐため、フラグをすぐに倒す
            episodeShouldEnd = false;

            // 全てのスフィアコライダーの衝突処理が終わった後で、
            // 1回だけエピソード終了を呼び出す
            EndEpisode();
        }
    }

    // --- ゴール／障害物の衝突判定 --- //
    public void CollisionCheckerHead(Collision collision)
    {
        // 1. 障害物(Cube)の判定
        if (collision.gameObject.name.Contains("Cube"))
        {
            collisionCountLog += 1;
            collisionCount[episodeCount2 - (episodeCount1 + 1)] += 1;
            UnityEngine.Debug.LogWarning("Collision!!");
        }

        // 2. ゴール(Goal)の判定
        if (collision.gameObject.name.Contains("Goal"))
        {
            // 一度だけカウントするためのフラグチェック
            if (goalFlg == 0)
            {
                goalFlg = 1; // フラグを即時ON
                timeUpFlg = 0; // 時間切れ扱いを無効化

                goalCountEval += 1;
                goalCountTrain += 1;
                uiGoalCount++; // UI用カウントを1回だけ加算

                // UIを即時更新
                if (goalCountText != null) goalCountText.text = $"Goals: {uiGoalCount}";

                // 報酬を与える（20251106準拠）
                //if (SceneManager.GetActiveScene().name == "SnakeRobot-Stage1")
                //{
                //    goalReward3 = (MaxStep - (actionStepCount * DecisionRequesterScript.DecisionPeriod)) * 0.00005f;
                //    AddReward(goalReward3);
                //    episodeReward += goalReward3;
                //}

                //if (goalCountTrain < 1600 && SceneManager.GetActiveScene().name == "SnakeRobot-Stage1")
                //{
                //    episodeReward += goalReward1;
                //    AddReward(goalReward1);
                //}
                //else
                //{
                //    episodeReward += goalReward2;
                //    AddReward(goalReward2);
                //}

                episodeReward += goalReward2;
                AddReward(goalReward2);

                // エピソード終了フラグ（EndEpisodeはOnActionReceived内で処理）
                episodeShouldEnd = true;

                UnityEngine.Debug.Log($"Goal Reached! (uiGoalCount={uiGoalCount})");
            }
        }
    }

    public void HeadTriggerEnter(Collider other)
    {
        //"StairTop" の報酬チェックは残します
        //if (other.CompareTag("StairTop"))
        //{
        //    // ▼▼▼ この値を大きくする ▼▼▼
        //    // AddReward(rwdTop); // 修正前: rwdTop は 0.3f
        //    AddReward(2.5f); // 修正後: 例えば1.5fなど、ゴール報酬(1.0f)よりも大きな値にする
        //    // ▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲▲

        //    headOnTop = true;
        //    UnityEngine.Debug.Log("[Top] Head on StairTop - BIG REWARD! (+1.5)");
        //}

        //// "AfterStair" の報酬チェックは残します
        //if (other.CompareTag("AfterStair"))
        //{
        //    // こちらも少し上げておくと良いかもしれません
        //    // AddReward(rwdAfter); // 修正前: rwdAfter は 0.5f
        //    AddReward(1.0f);   // 修正後
        //    UnityEngine.Debug.Log("[Reward] AfterStair (+1.0)");
        //}
    }

    public override void Heuristic(in ActionBuffers actionBuffers)
    {
        var a = actionBuffers.DiscreteActions;
        for (int i = 0; i < a.Length; i++) a[i] = 0;

        // ホイールの制御: a[0] (W/Sキー)
        if (Input.GetKey(KeyCode.W)) a[0] = 1;
        else if (Input.GetKey(KeyCode.S)) a[0] = 2;

        // 先頭Yawジョイントの制御: a[1] (A/Dキー)
        if (Input.GetKey(KeyCode.A)) a[1] = 1;
        else if (Input.GetKey(KeyCode.D)) a[1] = 2;

        // Pitch のモードは現在のラッチ状態から出す（G/H/TでcurrentSequenceModeを更新している前提）
        // SequenceMode: Inactive=0, Raising=1, Lowering=2
        if (currentSequenceMode == SequenceMode.Raising) a[2] = 1;
        else if (currentSequenceMode == SequenceMode.Lowering) a[2] = 2;
        else a[2] = 0;

        // targetJoint (0〜8) を a[3] に入れる
        // sequenceIndex は 0〜8 の想定なのでそのまま代入
        a[3] = Mathf.Clamp(sequenceIndex, 0, 8);

        // Pitch制御のキー操作 (G/H/Tキー)
        if (gPressedLatch)
        {
            gPressedLatch = false;
            if (currentSequenceMode != SequenceMode.Raising)
            {
                currentSequenceMode = SequenceMode.Raising;
                sequenceIndex = 0;
                UnityEngine.Debug.Log("[Sequence] Start RAISING");
            }
            else
            {
                sequenceIndex = Mathf.Min(sequenceIndex + 1, 8);
                UnityEngine.Debug.Log($"[Sequence] Raising to segment {sequenceIndex + 1}");
            }
        }
        if (hPressedLatch)
        {
            hPressedLatch = false;
            if (currentSequenceMode != SequenceMode.Lowering)
            {
                currentSequenceMode = SequenceMode.Lowering;
                sequenceIndex = 0;
                UnityEngine.Debug.Log("[Sequence] Start LOWERING");
            }
            else
            {
                sequenceIndex = Mathf.Min(sequenceIndex + 1, 8);
                UnityEngine.Debug.Log($"[Sequence] Lowering to segment {sequenceIndex + 1}");
            }
        }
        if (tPressedLatch)
        {
            tPressedLatch = false;
            currentSequenceMode = SequenceMode.Inactive;
            UnityEngine.Debug.Log("[Sequence] STOP");
        }
    }

    public void evaluation(int goalCountEval, int episodeCount2)
    {
        int timeOut = 100 - (goalCountEval + fallCount);
        UnityEngine.Debug.Log("到達回数[回]：" + goalCountEval);
        UnityEngine.Debug.Log("落下回数[回]：" + fallCount);
        UnityEngine.Debug.Log("時間切れ回数[回]：" + timeOut);
    }

    public void totalCollision(int[] collisionCount, int episodeCount2)
    {
        float totalCollision = 0.0f;
        for (int i = 0; i < episodeCount2; i++) totalCollision += collisionCount[i];
        UnityEngine.Debug.Log("瓦礫に衝突した回数[回]：" + totalCollision);
    }

    public float AngleTranslate(float angle)
    {
        if (angle > 180) angle -= 360.0f;
        return angle;
    }

    public void Logger()
    {
        string logFilePath = $"TrainLog_Stage{stageNumber}.csv";
        try
        {
            if (!File.Exists(logFilePath))
            {
                string header = "エピソード数,目的地到達（1なら到達0なら未到達）,フィールドから落下（1なら落下0なら未落下）,時間切れ（1なら時間切れ0なら時間内）,衝突回数,獲得報酬,エピソード完了時間,ステージ番号";
                File.AppendAllText(logFilePath, header + Environment.NewLine);
            }
            if (episodeCountAll > 0)
            {
                // ▼▼▼ ここから「時間切れ」判定ロジックを追加 ▼▼▼
                // (このコードは OnEpisodeBegin でフラグがリセットされる *前* に実行されます)

                // もし、前のエピソードが「ゴール(goalFlg=0)」でも「落下(fallFlg=0)」でもなかった場合
                if (goalFlg == 0 && fallFlg == 0)
                {
                    // それは「時間切れ」なので、timeUpFlgを1にセット (ログ用)
                    timeUpFlg = 1;

                    // そして、UIカウントが100回目以内なら「失敗」としてカウントする
                    // (uiCurrentStageEpisodeCount は、まだこのエピソード用にインクリメントされていないため、<=100 で 100回目をチェックできます)
                    if (uiCurrentStageEpisodeCount <= 100)
                    {
                        UnityEngine.Debug.Log("Time Up detected, counting as fail.");
                        uiFallCount++;
                    }
                }
                // ▲▲▲ 判定ロジックここまで ▲▲▲

                string data = string.Format("{0},{1},{2},{3},{4},{5},{6},{7}",
                    episodeCountAll,
                    goalFlg + goalReward3,
                    fallFlg,
                    timeUpFlg, // これで時間切れが 1 になる
                    collisionCountLog,
                    episodeReward,
                    actionStepCount * 0.1,
                    stageNumber);

                File.AppendAllText(logFilePath, data + Environment.NewLine);
            }
        }
        catch (Exception ex)
        {
            Console.WriteLine($"ログ書き込みエラー: {ex.Message}");
        }
    }

    public void ReadLatest100Logs()
    {
        episodeRewardMean100 = 0.0f;
        string logFilePath = $"TrainLog_Stage{stageNumber}.csv";
        try
        {
            if (!File.Exists(logFilePath))
            {
                UnityEngine.Debug.LogWarning("CSVログファイルが見つかりません: " + logFilePath);
                return;
            }

            string[] lines = File.ReadAllLines(logFilePath);
            if (lines.Length <= 1)
            {
                UnityEngine.Debug.Log("データがありません。");
                return;
            }

            var dataLines = lines.Skip(1).ToList();
            int takeCount = Mathf.Min(100, dataLines.Count);
            var latestLines = dataLines.Skip(Math.Max(0, dataLines.Count - takeCount)).ToList();

            foreach (var line in latestLines)
            {
                if (string.IsNullOrWhiteSpace(line)) continue;
                string[] values = line.Split(',');
                int episodeCountMean = int.Parse(values[0]);
                float goalRewardMean = float.Parse(values[1]);
                int fallFlgMean = int.Parse(values[2]);
                int timeUpFlgMean = int.Parse(values[3]);
                int collisionCountMean = int.Parse(values[4]);
                float rewardMean = float.Parse(values[5]);
                float episodeTimeMean = float.Parse(values[6]);
                float stageNumberMean = float.Parse(values[7]);

                episodeRewardMean100 += (goalRewardMean + fallFlgMean * fallReward + 200.0f * collisionCountMean * collisionReward) / 100.0f;
            }

            UnityEngine.Debug.Log($"直近100エピソードの平均報酬（計算値）: {episodeRewardMean100}");
        }
        catch (Exception ex)
        {
            UnityEngine.Debug.LogError($"CSVログ読み込みエラー: {ex.Message}");
        }
    }

    private void ResetRobotToInitialPosition()
    {
        for (int i = 0; i < 9; i++)
        {
            pitchCommandDeg[i] = 0f;
            yawCommandDeg[i] = 0f;
        }

        raiseSequenceActive = false;
        raiseSequenceIndex = 0;
        raiseSequenceTimer = 0f;

        for (int i = 0; i < 9; i++)
        {
            HingeJoint yawHinge = jointInfos[0].jointPairs[i].yawJoint.GetComponent<HingeJoint>();
            Rigidbody yawRb = jointInfos[0].jointPairs[i].yawJoint.GetComponent<Rigidbody>();
            if (yawRb != null)
            {
                yawRb.isKinematic = true;
                jointInfos[0].jointPairs[i].yawJoint.transform.position = yawJointInitialTransforms[i].position;
                jointInfos[0].jointPairs[i].yawJoint.transform.rotation = Quaternion.Euler(yawJointInitialTransforms[i].eulerAngles);
                yawRb.velocity = Vector3.zero;
                yawRb.angularVelocity = Vector3.zero;
                yawRb.isKinematic = false;
            }
            if (yawHinge != null)
            {
                var yawSpringStruct = yawHinge.spring;
                yawSpringStruct.targetPosition = yawCommandDeg[i];
                yawHinge.spring = yawSpringStruct;
            }

            Rigidbody pitchRb = jointInfos[0].jointPairs[i].pitchJoint.GetComponent<Rigidbody>();
            if (pitchRb != null)
            {
                pitchRb.isKinematic = true;
                jointInfos[0].jointPairs[i].pitchJoint.transform.position = pitchJointInitialTransforms[i].position;
                jointInfos[0].jointPairs[i].pitchJoint.transform.rotation = Quaternion.Euler(pitchJointInitialTransforms[i].eulerAngles);
                pitchRb.velocity = Vector3.zero;
                pitchRb.angularVelocity = Vector3.zero;
                pitchRb.isKinematic = false;
            }

            var pitchJoint = pitchConfigurableJoints[i];
            if (pitchJoint != null)
            {
                pitchJoint.targetRotation = Quaternion.identity;
            }
        }

        Rigidbody lastBodyRb = lastBody.GetComponent<Rigidbody>();
        if (lastBodyRb != null)
        {
            lastBodyRb.isKinematic = true;
            lastBody.transform.position = lastBodyInitialTransform.position;
            lastBody.transform.rotation = Quaternion.Euler(lastBodyInitialTransform.eulerAngles);
            lastBodyRb.velocity = Vector3.zero;
            lastBodyRb.angularVelocity = Vector3.zero;
            lastBodyRb.isKinematic = false;
        }

        for (int i = 0; i < 10; i++)
        {
            if (i < axleInfos[0].wheelPairs.Count)
            {
                GameObject leftWheel = axleInfos[0].wheelPairs[i].leftWheel;
                Rigidbody leftWheelRb = leftWheel.GetComponent<Rigidbody>();
                if (leftWheelRb != null)
                {
                    leftWheelRb.isKinematic = true;
                    leftWheel.transform.position = leftWheelInitialTransforms[i].position;
                    leftWheel.transform.rotation = Quaternion.Euler(leftWheelInitialTransforms[i].eulerAngles);
                    leftWheelRb.velocity = Vector3.zero;
                    leftWheelRb.angularVelocity = Vector3.zero;
                    leftWheelRb.isKinematic = false;
                }

                GameObject rightWheel = axleInfos[0].wheelPairs[i].rightWheel;
                Rigidbody rightWheelRb = rightWheel.GetComponent<Rigidbody>();
                if (rightWheelRb != null)
                {
                    rightWheelRb.isKinematic = true;
                    rightWheel.transform.position = rightWheelInitialTransforms[i].position;
                    rightWheel.transform.rotation = Quaternion.Euler(rightWheelInitialTransforms[i].eulerAngles);
                    rightWheelRb.velocity = Vector3.zero;
                    rightWheelRb.angularVelocity = Vector3.zero;
                    rightWheelRb.isKinematic = false;
                }
            }
        }
    }


}