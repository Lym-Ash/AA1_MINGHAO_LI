using UnityEngine;

namespace AA1.Motion
{

    public class ObstacleTag : MonoBehaviour
    {
        [Tooltip("Si está marcado, el volumen de la caja transportada también choca contra este obstáculo.")]
        public bool InflateForCarried = true;

        [Tooltip("Marca el suelo: se ignora el primer eslabón (la base está apoyada en él).")]
        public bool IsGround = false;
    }
}
