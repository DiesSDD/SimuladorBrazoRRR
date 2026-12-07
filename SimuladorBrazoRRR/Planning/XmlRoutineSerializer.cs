using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

using System.IO;
using System.Xml;
using System.Xml.Serialization;

namespace SimuladorBrazoRRR.Planning
{
    public static class XmlRoutineSerializer
    {
        public static void Save(string filePath, WaypointRoutine routine)
        {
            if (string.IsNullOrWhiteSpace(filePath))
                throw new ArgumentException("La ruta del archivo XML no puede estar vacía.");
            if (routine == null)
                throw new ArgumentNullException(nameof(routine));

            var serializer = new XmlSerializer(typeof(WaypointRoutine));
            var settings = new XmlWriterSettings
            {
                Indent = true,
                Encoding = new UTF8Encoding(false)
            };

            using (var writer = XmlWriter.Create(filePath, settings))
            {
                serializer.Serialize(writer, routine);
            }
        }

        public static WaypointRoutine Load(string filePath)
        {
            if (string.IsNullOrWhiteSpace(filePath) || !File.Exists(filePath))
                throw new FileNotFoundException("No se encontró el archivo XML seleccionado.", filePath);

            var serializer = new XmlSerializer(typeof(WaypointRoutine));
            var settings = new XmlReaderSettings
            {
                DtdProcessing = DtdProcessing.Prohibit
            };

            using (var reader = XmlReader.Create(filePath, settings))
            {
                var routine = serializer.Deserialize(reader) as WaypointRoutine;
                if (routine == null)
                    throw new InvalidOperationException("El archivo XML no contiene una rutina válida.");

                if (routine.Waypoints == null)
                    routine.Waypoints = new System.Collections.Generic.List<Waypoint>();

                return routine;
            }
        }
    }
}