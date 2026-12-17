// UnityGoalClick.cs  (v4: AudioListener 중복 정리 추가)
//
// [Shift + 왼쪽 클릭]        → 클릭한 바닥으로 실제 로봇 자율주행 (/goal_pose, RViz "2D Goal Pose"와 같음)
// [Ctrl + 왼쪽 누르고 끌기]   → "로봇이 지금 여기 있어"를 알려줌 (/initialpose, RViz "2D Pose Estimate"와 같음)
//                              누른 곳 = 로봇 자리, 끈 방향 = 로봇 앞쪽
//
// 넣는 곳: rosmentor (Ros Connector가 붙어 있는 곳)
// Inspector:  Topic = /goal_pose,  Map Origin = MapOrigin,  Robot = rosmentor
//             Send To Robot      : OFF면 Shift+클릭은 좌표만 Console에 출력
//             Allow Initial Pose : Ctrl+끌기 사용 여부 (기본 ON)

using UnityEngine;
using RosSharp.RosBridgeClient;
using RosPoseStamped = RosSharp.RosBridgeClient.MessageTypes.Geometry.PoseStamped;
using RosPoseCov = RosSharp.RosBridgeClient.MessageTypes.Geometry.PoseWithCovarianceStamped;
using RosPoseWithCov = RosSharp.RosBridgeClient.MessageTypes.Geometry.PoseWithCovariance;
using RosPose = RosSharp.RosBridgeClient.MessageTypes.Geometry.Pose;
using RosPoint = RosSharp.RosBridgeClient.MessageTypes.Geometry.Point;
using RosQuaternion = RosSharp.RosBridgeClient.MessageTypes.Geometry.Quaternion;
using RosHeader = RosSharp.RosBridgeClient.MessageTypes.Std.Header;
#if ENABLE_INPUT_SYSTEM
using UnityEngine.InputSystem;
#endif

public class UnityGoalClick : UnityPublisher<RosPoseStamped>
{
    [Tooltip("Robot Pose Sync가 쓰는 MapOrigin과 같은 오브젝트")]
    public Transform mapOrigin;

    [Tooltip("Unity 로봇 (rosmentor)")]
    public Transform robot;

    [Tooltip("OFF: Shift+클릭은 좌표만 Console에 출력 / ON: 실제 로봇에 목표 전송")]
    public bool sendToRobot = false;

    [Tooltip("Ctrl+끌기로 '로봇이 지금 여기 있어' 알려주기 사용")]
    public bool allowInitialPose = true;

    public string initialPoseTopic = "/initialpose";

    [Tooltip("표시 공 크기 (m)")]
    public float markerSize = 0.15f;

    private GameObject goalMarker, poseMarker;
    private string initPubId;
    private bool dragging;
    private Vector3 dragStart;

    private bool ready;

    // 로봇(rosbridge)과 연결이 끝난 뒤에 보낼 준비를 함 (Play 직후엔 아직 연결 전일 수 있음)
    protected override void Start() { KeepOneAudioListener(); StartCoroutine(WaitAndAdvertise()); }

    // 씬에 소리 듣는 곳(AudioListener)이 2개라서 Unity가 매 프레임 경고를 찍고 있었음
    // (Editor.log 170MB, Console 999+). 메인 카메라 것 하나만 남기고 나머지는 꺼서 Unity가 느려지지 않게 함
    private void KeepOneAudioListener()
    {
        AudioListener keep = (Camera.main != null) ? Camera.main.GetComponent<AudioListener>() : null;
        if (keep != null && !keep.enabled) keep = null;
        int off = 0;
        foreach (var l in FindObjectsByType<AudioListener>(FindObjectsSortMode.None))
        {
            if (!l.enabled) continue;
            if (keep == null) { keep = l; continue; }
            if (l != keep) { l.enabled = false; off++; }
        }
        if (off > 0) Debug.Log($"[GoalClick] 소리 듣는 곳(AudioListener)이 여러 개라 {off}개를 껐어요 (경고 도배 방지)");
    }

    private System.Collections.IEnumerator WaitAndAdvertise()
    {
        var rc = GetComponent<RosConnector>();
        while (rc == null || rc.RosSocket == null || rc.IsConnected == null || !rc.IsConnected.WaitOne(0))
            yield return new WaitForSeconds(0.5f);
        base.Start();
        initPubId = rc.RosSocket.Advertise<RosPoseCov>(initialPoseTopic);
        ready = true;
        Debug.Log("[GoalClick] 준비 완료: Shift+클릭 = 여기로 가 / Ctrl+끌기 = 로봇이 여기 있어");
    }

    private void Update()
    {
        bool down, up, shift, ctrl;
        Vector2 mousePos;
#if ENABLE_INPUT_SYSTEM
        if (Mouse.current == null || Keyboard.current == null) return;
        down = Mouse.current.leftButton.wasPressedThisFrame;
        up = Mouse.current.leftButton.wasReleasedThisFrame;
        shift = Keyboard.current.leftShiftKey.isPressed || Keyboard.current.rightShiftKey.isPressed;
        ctrl = Keyboard.current.leftCtrlKey.isPressed || Keyboard.current.rightCtrlKey.isPressed;
        mousePos = Mouse.current.position.ReadValue();
#else
        down = Input.GetMouseButtonDown(0);
        up = Input.GetMouseButtonUp(0);
        shift = Input.GetKey(KeyCode.LeftShift) || Input.GetKey(KeyCode.RightShift);
        ctrl = Input.GetKey(KeyCode.LeftControl) || Input.GetKey(KeyCode.RightControl);
        mousePos = Input.mousePosition;
#endif
        if (mapOrigin == null) { if (down) Debug.Log("[GoalClick] Map Origin 칸이 비어 있음"); return; }
        if (!ready) { if (down && (shift || ctrl)) Debug.Log("[GoalClick] 아직 로봇과 연결 전"); return; }

        // ---- Ctrl + 끌기: 로봇이 지금 여기 있어 ----
        if (allowInitialPose && down && ctrl && !shift)
        {
            if (FloorHit(mousePos, out Vector3 p)) { dragging = true; dragStart = p; ShowMarker(ref poseMarker, "PoseMarker", Color.blue, p); }
            return;
        }
        if (dragging && up)
        {
            dragging = false;
            if (!FloorHit(mousePos, out Vector3 end)) end = dragStart;
            SendInitialPose(dragStart, end);
            return;
        }

        // ---- Shift + 클릭: 여기로 가 ----
        if (down && shift && !ctrl)
        {
            if (!FloorHit(mousePos, out Vector3 hit)) return;
            ToMap(hit, out double gx, out double gy);
            double yaw = 0;
            if (robot != null) yaw = MapYaw(hit - robot.position);
            ShowMarker(ref goalMarker, "GoalMarker", Color.red, hit);
            Debug.Log($"[GoalClick] map x={gx:F2}, y={gy:F2}, yaw={yaw * 180 / System.Math.PI:F0}  (send={(sendToRobot ? "ON" : "OFF")})");
            if (!sendToRobot) return;

            Publish(new RosPoseStamped
            {
                header = new RosHeader { frame_id = "map" },
                pose = MakePose(gx, gy, yaw)
            });
            Debug.Log("[GoalClick] goal sent to robot");
        }
    }

    private void SendInitialPose(Vector3 start, Vector3 end)
    {
        ToMap(start, out double x, out double y);
        Vector3 dir = end - start; dir.y = 0f;
        double yaw;
        if (dir.magnitude > 0.15f) yaw = MapYaw(dir);
        else if (robot != null) { yaw = MapYaw(robot.forward); Debug.Log("[GoalClick] 끌기가 짧아서 방향은 지금 Unity 로봇 방향으로 보냄"); }
        else yaw = 0;

        var rc = GetComponent<RosConnector>();
        if (rc == null || rc.RosSocket == null || initPubId == null) { Debug.Log("[GoalClick] 로봇과 연결 안 됨 - initialpose 못 보냄"); return; }

        var cov = new double[36];
        cov[0] = 0.25; cov[7] = 0.25; cov[35] = 0.07;   // 위치 ±0.5m, 방향 ±15도 정도의 오차 허용
        var msg = new RosPoseCov
        {
            header = new RosHeader { frame_id = "map" },
            pose = new RosPoseWithCov { pose = MakePose(x, y, yaw), covariance = cov }
        };
        rc.RosSocket.Publish(initPubId, msg);
        Debug.Log($"[GoalClick] initialpose sent: x={x:F2}, y={y:F2}, yaw={yaw * 180 / System.Math.PI:F0}  → 이제 터미널에서 imspin");
    }

    // ---------- 계산 도우미 ----------
    private bool FloorHit(Vector2 mousePos, out Vector3 p)
    {
        p = Vector3.zero;
        if (Camera.main == null) { Debug.Log("[GoalClick] Main Camera가 없음"); return false; }
        if (!Physics.Raycast(Camera.main.ScreenPointToRay(mousePos), out RaycastHit hit, 100f))
        { Debug.Log("[GoalClick] 바닥을 못 찾음"); return false; }
        p = hit.point; return true;
    }

    // Unity 좌표 → 지도(map) 좌표 (RobotPoseSync의 반대: Unity z = ROS x, Unity -x = ROS y)
    private void ToMap(Vector3 world, out double x, out double y)
    {
        Vector3 local = mapOrigin.InverseTransformPoint(world);
        x = local.z; y = -local.x;
    }

    private double MapYaw(Vector3 worldDir)
    {
        Vector3 d = mapOrigin.InverseTransformDirection(worldDir);
        return System.Math.Atan2(-d.x, d.z);
    }

    private static RosPose MakePose(double x, double y, double yaw) => new RosPose
    {
        position = new RosPoint(x, y, 0),
        orientation = new RosQuaternion(0, 0, System.Math.Sin(yaw / 2), System.Math.Cos(yaw / 2))
    };

    private void ShowMarker(ref GameObject m, string name, Color c, Vector3 p)
    {
        if (m == null)
        {
            m = GameObject.CreatePrimitive(PrimitiveType.Sphere);
            m.name = name;
            Destroy(m.GetComponent<Collider>());
            m.GetComponent<Renderer>().material.color = c;
        }
        m.transform.localScale = Vector3.one * markerSize;
        m.transform.position = p + Vector3.up * markerSize * 0.5f;
    }
}
