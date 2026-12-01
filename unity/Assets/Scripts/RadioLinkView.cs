// v5 radio link: the pilot, interference zones, and what the link is doing.
//
// Unity -> Python (FRAME header "link", built in Json() every frame):
//   {"pilot":[x,y,z], "facing":deg, "walls":n, "buildings":n, "trees":n,
//    "zones":[{"x","y","z","kind","band","ch","eirp","duty"}]}      (Unity world, ch -1 = whole band)
//   Python does all the radio maths (core/drone_core/usecases/radio_link.py).
// Python -> Unity (COMMAND "link"): band, ch, sinr, margin, conn, lost, video, mbps, age, ctrl, held, fs
//
// Keys:  J  strong 2.4 GHz noise zone (jammer-like) ahead of the start on / off
//        K  busy Wi-Fi crowd around the pilot on / off
//        L  pilot turns their back to the drone / faces it again
using System.Collections.Generic;
using System.Globalization;
using System.Text;
using UnityEngine;

public class RadioLinkView : MonoBehaviour
{
    public static RadioLinkView Instance { get; private set; }

    public Transform drone;
    public Vector3 pilotStart = new Vector3(0, 0, -12);
    public Vector3 jammerPos = new Vector3(10, 2, 70);
    public float jammerRadiusShown = 12f;

    // what Python last told us (PythonBridge fills it)
    public struct Status
    {
        public string band, video, fs; public int ch; public float sinr, margin, lost, mbps, age, ctrl;
        public bool conn, held; public double time;
    }
    static readonly object _lock = new object();
    static Status _last;
    static readonly System.Diagnostics.Stopwatch _clock = System.Diagnostics.Stopwatch.StartNew();
    public static double Clock => _clock.Elapsed.TotalSeconds;
    public static Status Last { get { lock (_lock) return _last; } }
    /// <summary>Called by PythonBridge's reader thread with each COMMAND's "link" block.</summary>
    public static void SetStatus(Status s) { s.time = Clock; lock (_lock) _last = s; }
    public static bool HasStatus { get { var l = Last; return l.time > 0 && Clock - l.time < 2.0; } }
    public static bool VideoFrozen => HasStatus && Last.video == "frozen";
    public static string VideoLabel => HasStatus ? Last.video : "";

    class Zone { public GameObject go; public string kind, band; public int ch; public float eirp, duty; }
    readonly List<Zone> _jammer = new List<Zone>(), _crowd = new List<Zone>();
    bool _jammerOn, _crowdOn, _facingAway;
    Transform _pilot;
    LineRenderer _line;
    GUIStyle _style, _big;

    void Awake()
    {
        Instance = this;
        BuildPilot();
        var lineGo = new GameObject("LinkLine");
        lineGo.transform.SetParent(transform, false);
        lineGo.layer = SonarArray.DebugLayer;                  // the rig cameras don't film it
        _line = lineGo.AddComponent<LineRenderer>();
        _line.positionCount = 2;
        _line.startWidth = _line.endWidth = 0.08f;
        _line.material = new Material(Shader.Find("Sprites/Default"));
        _jammer.Add(MakeZone(jammerPos, jammerRadiusShown, new Color(1f, 0.1f, 0.1f, 0.18f), "jammer", "2.4", -1, 30f, 1f));
        var p = pilotStart;
        _crowd.Add(MakeZone(p + new Vector3(6, 2, 4), 1.2f, new Color(1f, 0.8f, 0.1f, 0.35f), "wifi", "2.4", 6, 20f, 0.6f));
        _crowd.Add(MakeZone(p + new Vector3(-12, 3, -6), 1.2f, new Color(1f, 0.8f, 0.1f, 0.35f), "wifi", "2.4", 1, 20f, 0.5f));
        _crowd.Add(MakeZone(p + new Vector3(15, 2, 12), 1.2f, new Color(1f, 0.8f, 0.1f, 0.35f), "wifi", "2.4", 11, 20f, 0.5f));
        _crowd.Add(MakeZone(p + new Vector3(2, 1.2f, -3), 0.6f, new Color(1f, 0.8f, 0.1f, 0.35f), "wifi", "2.4", 6, 15f, 0.35f));
        _crowd.Add(MakeZone(p + new Vector3(30, 4, 20), 1.2f, new Color(0.2f, 0.6f, 1f, 0.35f), "wifi", "5.8", 149, 23f, 0.4f));
        SetActive(_jammer, false);
        SetActive(_crowd, false);
    }

    void BuildPilot()
    {
        var root = new GameObject("Pilot").transform;
        root.position = pilotStart;
        var body = GameObject.CreatePrimitive(PrimitiveType.Capsule);
        body.name = "PilotBody";
        body.transform.SetParent(root, false);
        body.transform.localPosition = new Vector3(0, 0.9f, 0);
        body.GetComponent<Renderer>().material.color = new Color(0.2f, 0.35f, 0.9f);
        Destroy(body.GetComponent<Collider>());                 // not an obstacle for the link ray
        var ctrl = GameObject.CreatePrimitive(PrimitiveType.Cube);
        ctrl.name = "Controller";
        ctrl.transform.SetParent(root, false);
        ctrl.transform.localPosition = new Vector3(0, 1.2f, 0.35f);
        ctrl.transform.localScale = new Vector3(0.25f, 0.05f, 0.12f);
        ctrl.GetComponent<Renderer>().material.color = Color.black;
        Destroy(ctrl.GetComponent<Collider>());
        _pilot = root;
    }

    Zone MakeZone(Vector3 pos, float r, Color c, string kind, string band, int ch, float eirp, float duty)
    {
        var go = GameObject.CreatePrimitive(PrimitiveType.Sphere);
        go.name = "Interference_" + kind;
        go.transform.position = pos;
        go.transform.localScale = Vector3.one * 2f * r;
        go.layer = SonarArray.DebugLayer;
        Destroy(go.GetComponent<Collider>());
        var mat = new Material(Shader.Find("Sprites/Default")) { color = c };
        go.GetComponent<Renderer>().material = mat;
        return new Zone { go = go, kind = kind, band = band, ch = ch, eirp = eirp, duty = duty };
    }

    static void SetActive(List<Zone> zs, bool on) { foreach (var z in zs) z.go.SetActive(on); }

    void Update()
    {
        if (InputCompat.Down(KeyCode.J)) { _jammerOn = !_jammerOn; SetActive(_jammer, _jammerOn); }
        if (InputCompat.Down(KeyCode.K)) { _crowdOn = !_crowdOn; SetActive(_crowd, _crowdOn); }
        if (InputCompat.Down(KeyCode.L)) _facingAway = !_facingAway;
        if (drone != null)
        {
            // pilot faces the drone (or away from it)
            var to = drone.position - _pilot.position; to.y = 0;
            if (to.sqrMagnitude > 0.01f)
            {
                var face = Quaternion.LookRotation(_facingAway ? -to : to, Vector3.up);
                _pilot.rotation = Quaternion.Slerp(_pilot.rotation, face, 2f * Time.deltaTime);
            }
            _line.SetPosition(0, _pilot.position + Vector3.up * 1.2f);
            _line.SetPosition(1, drone.position);
            Color c = !HasStatus ? new Color(0.6f, 0.6f, 0.6f) : !Last.conn ? new Color(0.5f, 0.5f, 0.5f)
                    : Last.margin > 10 ? new Color(0.1f, 0.85f, 0.2f) : Last.margin > 3 ? new Color(1f, 0.8f, 0.1f)
                    : new Color(1f, 0.15f, 0.1f);
            _line.startColor = _line.endColor = c;
        }
    }

    /// <summary>FRAME header block: geometry and interference, in Unity world coordinates.</summary>
    public string Json()
    {
        var ci = CultureInfo.InvariantCulture;
        System.Func<float, string> F = x => x.ToString("0.###", ci);
        Vector3 head = _pilot.position + Vector3.up * 1.2f;
        int walls = 0, buildings = 0, trees = 0;
        if (drone != null)
        {
            var d = drone.position - head;
            var hits = Physics.RaycastAll(head, d.normalized, d.magnitude, ~0, QueryTriggerInteraction.Ignore);
            foreach (var h in hits)
            {
                var t = h.collider.transform;
                if (t.IsChildOf(drone) || t.root == _pilot) continue;
                string n = h.collider.name.ToLowerInvariant() + " " + t.root.name.ToLowerInvariant();
                if (n.Contains("target") || n.Contains("decoy") || n.Contains("person") || n.Contains("ground")) continue;
                if (n.Contains("tree") || n.Contains("branch") || n.Contains("leaf")) { trees++; continue; }
                var b = h.collider.bounds.size;
                if (Mathf.Min(b.x, b.z) < 0.8f) walls++; else buildings++;
            }
        }
        var sb = new StringBuilder(256);
        sb.Append("{\"pilot\":[").Append(F(head.x)).Append(',').Append(F(head.y)).Append(',').Append(F(head.z)).Append(']')
          .Append(",\"facing\":").Append(F(_pilot.eulerAngles.y))
          .Append(",\"walls\":").Append(walls).Append(",\"buildings\":").Append(buildings).Append(",\"trees\":").Append(trees)
          .Append(",\"zones\":[");
        bool first = true;
        foreach (var list in new[] { _jammer, _crowd })
            foreach (var z in list)
            {
                if (!z.go.activeSelf) continue;
                if (!first) sb.Append(',');
                first = false;
                var p = z.go.transform.position;
                sb.Append("{\"x\":").Append(F(p.x)).Append(",\"y\":").Append(F(p.y)).Append(",\"z\":").Append(F(p.z))
                  .Append(",\"kind\":\"").Append(z.kind).Append("\",\"band\":\"").Append(z.band)
                  .Append("\",\"ch\":").Append(z.ch).Append(",\"eirp\":").Append(F(z.eirp))
                  .Append(",\"duty\":").Append(F(z.duty)).Append('}');
            }
        sb.Append("]}");
        return sb.ToString();
    }

    void OnGUI()
    {
        if (_style == null)
        {
            _style = new GUIStyle(GUI.skin.box) { alignment = TextAnchor.UpperLeft, fontSize = 13 };
            _style.normal.textColor = Color.white;
            _big = new GUIStyle(GUI.skin.label) { alignment = TextAnchor.MiddleCenter, fontSize = 26, fontStyle = FontStyle.Bold };
        }
        string keys = $"J noise zone {(_jammerOn ? "ON" : "off")}   K Wi-Fi crowd {(_crowdOn ? "ON" : "off")}   " +
                      $"L pilot {(_facingAway ? "faces AWAY" : "faces drone")}";
        string text;
        if (!HasStatus) text = "RADIO LINK: not simulated (run main.py with --link)\n" + keys;
        else
        {
            var s = Last;
            text = $"RADIO LINK  {s.band} GHz ch {s.ch}   SINR {s.sinr:0} dB   margin {s.margin:0} dB   control {s.ctrl:0} ms\n" +
                   $"video {s.video}  {s.mbps:0.0} Mbit/s  {s.age:0} ms old" +
                   (s.held ? "   RANGE GUARD holding" : "") + (string.IsNullOrEmpty(s.fs) ? "" : "   " + s.fs) + "\n" + keys;
        }
        GUI.Box(new Rect(10, Screen.height - 74, 620, 64), text, _style);
        if (HasStatus && !Last.conn)
        {
            _big.normal.textColor = new Color(1f, 0.2f, 0.15f);
            GUI.Label(new Rect(0, Screen.height * 0.3f, Screen.width, 40),
                      $"SIGNAL LOST {Last.lost:0.0} s" + (Last.lost >= 3f ? "  ->  " + (string.IsNullOrEmpty(Last.fs) ? "RETURN HOME" : Last.fs) : ""), _big);
        }
    }

    void OnDestroy() { if (Instance == this) Instance = null; }
}
