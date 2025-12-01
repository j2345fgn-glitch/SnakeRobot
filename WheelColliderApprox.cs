using UnityEngine;

public class WheelColliderApprox : MonoBehaviour
{
    public int sphereCount = 12; // 何個並べるか（多いほど円形に近づく）
    public float radius = 0.5f; // タイヤの半径
    public float sphereRadius = 0.1f; // 各Sphere Colliderの半径

    public Vector3 offset = Vector3.zero; // タイヤのオフセット
    public PhysicMaterial material; // PhysicMaterialを設定
    void Start()
    {
        // 既存のColliderは削除しておく
        foreach (var c in GetComponents<Collider>())
        {
            Destroy(c);
        }

        for (int i = 0; i < sphereCount; i++)
        {
            float angle = (2 * Mathf.PI / sphereCount) * i;
            float y = Mathf.Cos(angle) * radius;
            float z = Mathf.Sin(angle) * radius;

            GameObject sphere = new GameObject("SphereCollider_" + i);
            sphere.transform.parent = this.transform;
            sphere.transform.localPosition = new Vector3(0, y, z) + offset;
            sphere.transform.localRotation = Quaternion.identity;

            SphereCollider sc = sphere.AddComponent<SphereCollider>();
            sc.radius = sphereRadius;
            sc.material = material;
        }
    }
}