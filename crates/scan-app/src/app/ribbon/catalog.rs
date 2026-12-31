use super::*;
use WorkflowStage::*;

use crate::panels::Workspace;

type Text = (&'static str, &'static str);

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum Owner {
    Shell,
    Edit,
    Align,
    Mesh,
    Metrology,
    Special,
    Scan,
    Export,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) enum Interaction {
    Immediate,
    Toggle,
    Operation,
    Live,
    Interactive,
    Guided,
    Wizard,
}
#[derive(Clone, Copy)]
pub(crate) struct Item {
    pub id: Tool,
    pub icon: Icon,
    pub label: Text,
    pub tip: Text,
}
macro_rules! tools {
 ($($id:ident $owner:ident $kind:ident $icon:ident $de:literal $en:literal $help:literal $hint:literal;)*) => {
 #[derive(Clone, Copy, PartialEq, Eq, Debug, Hash)]
 pub(crate) enum Tool { $($id,)* }
 impl Tool {
 pub(super) fn owner(self) -> Owner { match self { $(Self::$id => Owner::$owner,)* } }
 pub(super) fn interaction(self) -> Interaction { match self { $(Self::$id => Interaction::$kind,)* } }
 pub fn key(self) -> &'static str { match self { $(Self::$id => stringify!($id),)* } }
 pub fn item(self) -> Item { match self { $(Self::$id => Item{id:self,icon:Icon::$icon,label:($de,$en),tip:($help,$hint)},)* } }
 }
 pub(super) const ALL: &[Tool] = &[$(Tool::$id,)*];
 };
}
// Keys are persisted. Keep them stable when translating or regrouping tools.
tools! {
 FusionCloud Edit Guided Grid "Fusionsmodell" "Fusion model" "Messungen prüfen und als Oberflächennetz oder Punktwolke übernehmen" "Preview measurements and create a surface mesh or point cloud";
 CloneCloud Edit Immediate Follow "Original klonen" "Clone original" "Unveränderten Ausgangsstand als Arbeitskopie öffnen" "Open a working copy of the original cloud";
 BoxPick Shell Interactive BoxSelect "Rechteck" "Rectangle" "Rechteck über Punkte ziehen" "Drag a rectangle over points";
 Lasso Shell Interactive LassoSelect "Lasso" "Lasso" "Freie Auswahl zeichnen" "Draw a freeform selection";
 ConnectedBody Shell Interactive BodySelect "Körper" "Connected body" "Punkt anklicken: alle über den maximalen 3D-Abstand verbundenen Punkte auswählen" "Click a point to select all points linked by the maximum 3D gap";
 Brush Shell Interactive BrushSelect "Pinsel" "Brush" "Punkte mit dem Pinsel auswählen" "Paint a point selection";
 Selection Edit Guided Markers "Punkte & Marker" "Points & markers" "Markierungen und Punkte im Modell auswählen" "Select markers and points in the model";
 Invert Shell Immediate Refresh "Umkehren" "Invert" "Punktauswahl umkehren" "Invert point selection";
 Clear Shell Immediate Reset "Aufheben" "Clear" "Punktauswahl aufheben" "Clear point selection";
 DeletePoints Edit Operation Trash "Punkte löschen" "Delete points" "Ausgewählte Punkte entfernen" "Remove selected points";
 DeleteMarkers Edit Operation Trash "Marker löschen" "Delete markers" "Ausgewählte Marker entfernen" "Remove selected markers";
 Outliers Edit Operation LaserLines "Ausreißer" "Outliers" "Statistischer Abstandsfilter. Prüfe vor dem Löschen besonders Endpunkte und dünne Strukturen." "Statistical distance filter. Check endpoints and thin structures before deleting matches.";
 Balance Edit Operation Grid "Messdichte ausgleichen" "Balance density" "Wiederholungen bei Stillstand begrenzen und eine separate Punktwolke erstellen" "Limit repeated measurements at standstill and create a separate point cloud";
 Floor Edit Interactive Align "Boden entfernen" "Remove floor" "Bodenebene bestimmen und entfernen" "Detect and remove the floor plane";
 Islands Edit Operation Grid "Inseln" "Islands" "Isolierte Bereiche nach Größe filtern" "Filter isolated components by size";
 Quality Edit Operation Eye "Qualitätsfilter" "Quality filter" "Messpunkte nach Qualität filtern" "Filter points by scan quality";
 Smooth Mesh Operation Mesh "Ganzes Netz glätten" "Smooth mesh" "Taubin-Glättung mit den Netz-Einstellungen anwenden" "Apply the current Taubin smoothing preset";
 Coordinates Align Operation Align "Koordinaten" "Coordinates" "Werkzeuge für das Weltkoordinatensystem öffnen" "Open world alignment controls";
 Base Align Interactive Markers "Drei Punkte" "Three points" "Drei Punkte auf der Grundfläche wählen" "Pick three points on the base";
 Transform Align Operation Edit "Verschieben" "Transform" "Feinrotation und Verschiebung einstellen" "Fine rotation and translation";
 Multi Align Guided Follow "Multi-Scan" "Multi-scan" "Scans paarweise ausrichten und verbinden" "Align and merge scan pairs";
 Register Align Guided Refresh "Registrieren" "Register" "Scans automatisch registrieren" "Automatically register scans";
 Merge Align Guided Mesh "Vereinen" "Merge" "Ausgerichtete Scans zusammenführen" "Merge aligned scans";
 SmoothFusion Mesh Guided SmoothFusion "Fusion glätten" "Smooth fusion" "Gespeichertes Originalvolumen vor der Vernetzung glätten und als Kopie übernehmen" "Preview smoothing of the original fusion volume before meshing and save a copy";
 SolidCopy Mesh Operation SolidCopy "Wasserdichte Kopie" "Watertight copy" "Aus dem gewählten Netz einen geprüften Körper erzeugen. Öffnungen können geschlossen werden." "Build a checked solid from the selected mesh. Openings may be closed.";
 Generate Mesh Operation Mesh "Vernetzen" "Build mesh" "Kanten verrunden, Löcher schließen oder einen Volumenkörper erzeugen" "Round edges, close holes or build a solid";
 Precision Mesh Guided Focus "Präzision" "Precision" "Präzisionsrekonstruktion öffnen" "Open precision reconstruction";
 Reconstruct Mesh Operation LaserLines "Rekonstruktion" "Reconstruct" "Erweiterte Rekonstruktion einstellen" "Configure advanced reconstruction";
 Fill Mesh Operation Refresh "Löcher automatisch schließen" "Auto-fill holes" "Alle passenden Löcher mit den Reparaturwerten schließen" "Fill all matching holes using repair settings";
 Manual Special Interactive LassoSelect "Löcher füllen" "Pick holes" "Lochrand wählen und Vorschau prüfen" "Select a boundary and inspect the preview";
 Decimate Mesh Operation Grid "Vereinfachen" "Simplify" "Dreiecksanzahl reduzieren" "Reduce triangle count";
 Paint Special Guided PaintRegion "Region malen" "Paint region" "Schrift schützen, glätten oder Messdetails lokal neu fusionieren (Test)" "Protect lettering, smooth patches or replay measured detail locally (test)";
 Features Mesh Guided Markers "Merkmale" "Features" "Geometriemerkmale untersuchen" "Inspect geometric features";
 Variants Mesh Guided FolderOpen "Varianten" "Variants" "Gespeicherte Varianten verwalten" "Manage saved variants";
 Deviation Mesh Guided Metrology "Abweichungen" "Deviation" "Netzabweichungen untersuchen" "Inspect mesh deviations";
 Bake Special Operation Texture "UV berechnen" "Bake texture" "UV-Atlas und Textur für das aktive Netz berechnen" "Compute atlas and texture for the selected mesh";
 UV Shell Toggle Eye "UV-Vorschau" "UV preview" "Textur anzeigen" "Show textured shading";
 Color Shell Toggle Texture "Punktfarben" "Vertex colors" "Farben der Eckpunkte anzeigen" "Show vertex colors";
 Matcap Shell Toggle Mesh "Matcap" "Matcap" "Oberflächendetails hervorheben" "Inspect surface detail";
 Solid Shell Toggle Grid "Einfarbig" "Solid" "Ohne Textur anzeigen" "Show without texture";
 Cylinder Metrology Guided Metrology "Zylinder" "Cylinder" "Zum Messen einen Wandpunkt anklicken" "Pick a wall point to measure a cylinder";
 Plane Metrology Guided Grid "Ebene" "Plane" "Bezugsebene aus einer oder mehreren Teilflächen messen" "Measure a datum plane from one or more patches";
 Sphere Metrology Operation Focus "Kugel" "Sphere" "Kugel an das Objekt anpassen" "Fit a sphere to the object";
 Cone Metrology Operation Align "Kegel" "Cone" "Kegel an das Objekt anpassen" "Fit a cone to the object";
 Section Metrology Operation LaserLines "Querschnitt" "Section" "Schnitt mit Achse und Versatz aus dem Inspektor erstellen" "Slice using inspector axis and offset";
 Fit Shell Immediate Focus "Einpassen" "Fit view" "Aktives Objekt im Bild zentrieren" "Frame the active object";
 FitCylinder Metrology Operation Metrology "Zylinder fitten" "Fit cylinder" "Zylinder an die Geometrie anpassen" "Fit a cylinder to the object";
 Datum Metrology Operation Align "Bezug 3-2-1" "Datum 3-2-1" "Nicht verfügbar: Gemessene Bezüge erforderlich" "Unavailable: measured datums required";
 Heatmap Metrology Operation Texture "Farbkarte" "Heatmap" "Abstand zum nächsten Referenzpunkt oder Netzeckpunkt in mm, ohne Vorzeichen" "Unsigned distance to the nearest reference point or mesh vertex in mm";
 ImportCad Metrology Operation FolderOpen "CAD importieren" "Import CAD" "STEP-Referenz importieren" "Import STEP reference";
 Reports Metrology Guided FolderOpen "Messberichte" "Reports" "Zylindermessungen anzeigen" "Inspect cylinder measurements";
 Grid Shell Toggle Grid "Raster" "Grid" "Bodenraster umschalten" "Toggle floor grid";
 Undo Shell Immediate Undo "Rückgängig" "Undo" "Letzte Änderung zurücknehmen" "Undo the last change";
 Redo Shell Immediate Redo "Wiederholen" "Redo" "Änderung erneut anwenden" "Redo the change";
 ResetView Shell Immediate Reset "Kamera zurücksetzen" "Reset camera" "Standardansicht wiederherstellen" "Restore the default camera";
 CaptureMode Scan Live Settings "Scan-Einstellungen" "Scan settings" "Vorlagen und Expertenmodus für den nächsten Scan" "Presets and expert mode for the next scan";
 Device Scan Live Scan "Scanner" "Scanner" "Scanner auswählen und Verbindung prüfen" "Select scanner and check connection";
 CaptureSetup Scan Live LaserLines "Scanmodus" "Scan mode" "Modus, Tracking und Farbe einstellen" "Configure mode, tracking and color";
 Exposure Scan Live Camera "Belichtung" "Exposure" "Belichtung und Beleuchtung anpassen" "Adjust exposure and lighting";
 Fusion Scan Live Grid "Fusion" "Fusion" "Auflösung und Filter einstellen" "Configure resolution and filters";
 MarkerMap Scan Live Markers "Markerkarte" "Marker map" "Globale Markerkarte speichern, laden oder löschen" "Save, load or clear the global marker map";
 ScanProfiles Scan Live Save "Scanvorlagen" "Scan presets" "Scanvorlagen verwalten" "Manage scan presets";
 ScanDiagnostics Scan Live Terminal "Diagnose" "Diagnostics" "Scanner und Aufnahme prüfen" "Inspect scanner and capture";
 ExportObject Export Operation Export "Objekt exportieren" "Export object" "Format für das aktive Objekt wählen" "Choose a format for the active object";
 ExportProject Export Guided Save "Projekt" "Project" "Projekte öffnen, speichern und verwalten" "Open, save and manage projects";
 Portable Export Guided FolderOpen "Projektarchiv" "Project archive" "Transportables Projekt importieren oder exportieren" "Import or export a portable project";
 CalibrationWizard Shell Wizard Settings "Kalibrierung" "Calibration" "Geführte Kalibrierung öffnen" "Open the calibration wizard";
 Preferences Shell Immediate Settings "Einstellungen" "Preferences" "Darstellung und Bedienung anpassen" "Customize appearance and controls";
 Diagnostics Shell Immediate Terminal "Systeminfo" "System info" "Version und Grafikgeräte prüfen" "Check version and graphics devices";
}
use Tool::*;

pub(crate) const SCAN_PARAMETERS: &[Tool] = &[
    CaptureMode,
    Device,
    CaptureSetup,
    Exposure,
    Fusion,
    MarkerMap,
    ScanProfiles,
];
pub(super) struct Group(pub Text, pub &'static [Tool], pub &'static [Tool]);
impl Group {
    pub(super) fn contents(&self, pins: &[Tool]) -> (Vec<Tool>, Vec<Tool>) {
        let Group(_, primary, extra) = self;
        let items = primary
            .iter()
            .flat_map(|&t| std::iter::once(t).chain(t.variants().iter().copied()))
            .chain(extra.iter().copied())
            .collect::<Vec<_>>();
        // Promote variants and overflow entries without changing the footer menu.
        let mut tiles = primary.to_vec();
        for &pin in pins {
            if items.contains(&pin) && !tiles.contains(&pin) {
                tiles.push(pin);
            }
        }
        (tiles, items)
    }
}

// Primary tiles, followed by catalog-only entries. Variants belong to their parent.
pub(super) fn groups(stage: WorkflowStage) -> &'static [Group] {
    match stage {
        Edit => &[
            Group(("Modell", "Model"), &[FusionCloud, CloneCloud], &[]),
            Group(
                ("Auswahl", "Selection"),
                &[BoxPick, Selection],
                &[Invert, Clear, DeletePoints, DeleteMarkers],
            ),
            Group(
                ("Bereinigen", "Cleanup"),
                &[Outliers, Balance, Floor],
                &[Islands, Quality],
            ),
        ],
        Align => &[
            Group(
                ("Bezugssystem", "Reference"),
                &[Coordinates, Base, Transform],
                &[],
            ),
            Group(
                ("Registrierung", "Registration"),
                &[Multi, Register, Merge],
                &[],
            ),
        ],
        Mesh => &[
            Group(("Aufbau", "Build"), &[Generate, Precision, SmoothFusion], &[Reconstruct]),
            Group(("Reparatur", "Repair"), &[Fill, Manual, SolidCopy], &[]),
            Group(
                ("Oberfläche", "Surface"),
                &[Smooth, Decimate, Paint],
                &[Features],
            ),
        ],
        Texture => &[
            Group(("Texturierung", "Mapping"), &[Bake], &[]),
            Group(("Darstellung", "Shading"), &[UV], &[]),
        ],
        Metrology => &[
            Group(("Messung", "Measure"), &[Cylinder, Plane], &[]),
            Group(
                ("Analyse", "Analysis"),
                &[Section, Deviation, Reports],
                &[Heatmap, Datum, ImportCad],
            ),
            Group(("Ergebnisse", "Results"), &[Variants], &[]),
        ],
        Scan => &[
            Group(("Scannen", "Scan"), SCAN_PARAMETERS, &[]),
            Group(("Diagnose", "Diagnostics"), &[ScanDiagnostics], &[]),
        ],
        Export => &[
            Group(("Objekte", "Objects"), &[ExportObject], &[]),
            Group(("Projekte", "Projects"), &[ExportProject, Portable], &[]),
        ],
    }
}
impl Tool {
    pub(crate) fn workspace(self) -> Option<Workspace> {
        if self == CalibrationWizard {
            return Some(Workspace::Calibration);
        }
        self.stage().map(WorkflowStage::workspace)
    }
    pub fn variants(self) -> &'static [Self] {
        match self {
            BoxPick => &[Lasso, Brush, ConnectedBody],
            UV => &[Color, Matcap, Solid],
            Plane => &[Sphere, FitCylinder, Cone],
            _ => &[],
        }
    }
    pub fn stage(self) -> Option<WorkflowStage> {
        WorkflowStage::ALL.into_iter().find(|&stage| {
            groups(stage).iter().any(|g| {
                g.1.iter()
                    .chain(g.2)
                    .any(|&t| t == self || t.variants().contains(&self))
            })
        })
    }
}
