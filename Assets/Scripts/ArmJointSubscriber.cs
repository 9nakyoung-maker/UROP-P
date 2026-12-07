using System;
using System.Collections.Generic;
using UnityEngine;
using RosSharp.RosBridgeClient;

[Serializable]
public class SubBusServoPosition : Message
{
    public const string RosMessageName = "ros_robot_controller_msgs/msg/ServoPosition";
    public ushort id;
    public ushort position;
}

[Serializable]
public class SubSetBusServoPosition : Message
{
    public const string RosMessageName = "ros_robot_controller_msgs/msg/ServosPosition";
    public double duration;
    public SubBusServoPosition[] position;
}

public class ArmJointSubscriber : UnitySubscriber<SubSetBusServoPosition>
{
    [Header("시작 자세 (실제 로봇 drive 자세 펄스값: ID 1~5)")]
    public int[] initialPulses = { 495, 676, 30, 129, 501 };

    [Header("회전 방향 보정 (반대로 꺾이면 1 <-> -1 변경)")]
    public float[] directionSigns = { 1f, -1f, -1f, -1f, 1f };

    [Header("중앙 기준 펄스 (기본 500)")]
    public int[] centerPulses = { 500, 500, 500, 500, 500 };

    [Header("피벗 보정 (기본 OFF: 관절 원점 기준 회전)")]
    [Tooltip("Visuals가 링크 원점에서 약 0.29m 떨어져 있어서, 켜면 팔이 몸통에서 떨어져 큰 원을 그리며 돎. 끈 상태 유지 권장")]
    public bool usePivotCorrection = false;

    private class JointInfo
    {
        public Transform target;
        public ArticulationBody ab;
        public Vector3 axis;
        public Quaternion initRot;
        public Vector3 initPos;
        public Vector3 pivot;
        public float currentDeg;
        public float startDeg;
        public float targetDeg;
    }

    private readonly Dictionary<int, JointInfo> servoMap = new Dictionary<int, JointInfo>();
    private readonly object dataLock = new object();
    private float moveDuration = 0.5f;
    private float elapsed = 0.5f;
    private bool hasNewCmd = false;
    private float pendingDuration = 0.5f;

    protected override void Start()
    {
        Topic = "/ros_robot_controller/bus_servo/set_position";
        SetupJoints();
        ApplyInitialPose();
        base.Start();
    }

    private void SetupJoints()
    {
        // URDF 힌지 축이 붙어있으면 먼저 읽어오고 물리 관절 충돌 제거
        var urdfAxes = new Dictionary<Transform, Vector3>();
        foreach (var hj in GetComponentsInChildren<HingeJoint>(true))
            urdfAxes[hj.transform] = hj.axis.sqrMagnitude > 1e-6f ? hj.axis.normalized : Vector3.up;

        foreach (var mb in GetComponentsInChildren<MonoBehaviour>(true))
        {
            string n = mb.GetType().Name;
            if (n.StartsWith("UrdfJoint") || n == "UrdfInertial" || n.Contains("JointLimitsManager") || n.StartsWith("JointState"))
                DestroyImmediate(mb);
        }
        foreach (var jnt in GetComponentsInChildren<UnityEngine.Joint>(true))
            DestroyImmediate(jnt);
        foreach (var rb in GetComponentsInChildren<Rigidbody>(true))
            rb.isKinematic = true;

        string[] linkNames = { "link1", "link2", "link3", "link4", "link5" };
        // URDF 기준 기본 축 (Z축 수직, Y축 수평) -> Unity 변환 축
        Vector3[] fallbackAxes = { Vector3.up, Vector3.forward, Vector3.forward, Vector3.forward, Vector3.up };
        var all = GetComponentsInChildren<Transform>(true);

        for (int i = 0; i < 5; i++)
        {
            Transform t = FindPart(all, linkNames[i]);
            if (t == null) continue;

            Vector3 axis = urdfAxes.TryGetValue(t, out Vector3 a) ? a : fallbackAxes[i];
            Vector3 pivot = Vector3.zero;
            Transform vis = t.Find("Visuals");
            if (vis != null)
            {
                Vector3 p = t.InverseTransformPoint(vis.position);
                if (p.magnitude > 0.005f) pivot = p;
            }

            servoMap[i + 1] = new JointInfo
            {
                target = t,
                ab = t.GetComponent<ArticulationBody>(),
                axis = axis,
                initRot = t.localRotation,
                initPos = t.localPosition,
                pivot = pivot
            };
        }
    }

    private void ApplyInitialPose()
    {
        for (int i = 0; i < 5; i++)
        {
            int id = i + 1;
            if (!servoMap.TryGetValue(id, out JointInfo j)) continue;

            float deg = PulseToDegree(id, initialPulses[i]);
            j.currentDeg = j.startDeg = j.targetDeg = deg;
            SetVisualAngle(j, deg);
        }
    }

    private float PulseToDegree(int id, int pulse)
    {
        int idx = id - 1;
        int center = (idx >= 0 && idx < centerPulses.Length) ? centerPulses[idx] : 500;
        float sign = (idx >= 0 && idx < directionSigns.Length) ? directionSigns[idx] : 1f;
        return (pulse - center) * 0.24f * sign;
    }

    private Transform FindPart(Transform[] all, string partName)
    {
        foreach (var t in all)
            if (t.name.Equals(partName, StringComparison.OrdinalIgnoreCase))
                return t;
        return null;
    }

    protected override void ReceiveMessage(SubSetBusServoPosition msg)
    {
        if (msg == null || msg.position == null) return;

        lock (dataLock)
        {
            pendingDuration = Mathf.Max(0.05f, (float)msg.duration);
            foreach (var p in msg.position)
            {
                if (servoMap.TryGetValue(p.id, out JointInfo j))
                {
                    j.startDeg = j.currentDeg;
                    j.targetDeg = PulseToDegree(p.id, p.position);
                }
            }
            hasNewCmd = true;
        }
    }

    private void Update()
    {
        lock (dataLock)
        {
            if (hasNewCmd)
            {
                moveDuration = pendingDuration;
                elapsed = 0f;
                hasNewCmd = false;
            }
        }

        if (elapsed < moveDuration)
        {
            elapsed += Time.deltaTime;
            float t = Mathf.Clamp01(elapsed / moveDuration);

            foreach (var kv in servoMap)
            {
                JointInfo j = kv.Value;
                j.currentDeg = Mathf.Lerp(j.startDeg, j.targetDeg, t);
                SetVisualAngle(j, j.currentDeg);
            }
        }
    }

    private void SetVisualAngle(JointInfo j, float deg)
    {
        if (j.ab != null && j.ab.jointType == ArticulationJointType.RevoluteJoint)
        {
            var d = j.ab.xDrive;
            d.target = deg;
            j.ab.xDrive = d;
        }
        else if (j.target != null)
        {
            Quaternion r = Quaternion.AngleAxis(deg, j.axis);
            j.target.localRotation = j.initRot * r;
            if (usePivotCorrection)
            {
                Vector3 s = j.target.localScale;
                Vector3 offset = j.pivot - r * j.pivot;
                j.target.localPosition = j.initPos + j.initRot * Vector3.Scale(s, offset);
            }
            else
            {
                // URDF 링크 원점 = 관절 위치이므로 위치는 그대로 두고 회전만 적용 (몸통에 붙은 채로 꺾임)
                j.target.localPosition = j.initPos;
            }
        }
    }
}