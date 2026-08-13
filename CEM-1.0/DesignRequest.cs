using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace Red_CEM
{
    public class DesignRequest
    {
        public enum EngineCategory { ROCKET, AUTOMOTIVE, LEVITATION }
        public EngineCategory Category;
        public float TargetOutput;        // N for Rocket, HP for Bike
        public float OperatingPressure;   // Pa
        public string MaterialType;       // e.g., "Inconel_718"
        public float SafetyFactor;        // SF
    }
}
