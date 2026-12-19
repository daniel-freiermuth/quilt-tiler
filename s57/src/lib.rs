//! S-57 Electronic Navigational Chart data model.
//!
//! Shared types produced by chart parsers (OESU, native S-57, …) and
//! consumed by tile writers and other chart processing tools.
#![deny(clippy::indexing_slicing)]
#![cfg_attr(
    test,
    allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

mod coverage;
mod edition_date;

// ── Feature data model ───────────────────────────────────────────────────────

use std::collections::HashMap;

pub use coverage::resolve_coverage;
pub use edition_date::EditionDate;
use geo_types::{Coord, LineString, MultiPolygon, Point, Polygon};

#[derive(Debug, Clone)]
pub enum AttrValue {
    Int(u32),
    Double(f64),
    Str(String),
}

#[derive(Debug, Clone)]
pub struct Attribute {
    pub code: u16,
    pub value: AttrValue,
}

#[derive(Debug, Clone)]
pub enum Geometry {
    None,
    Point(Point),
    Soundings(Vec<(Point, f64)>), // (position, depth)
    Line(LineString),             // single stroke (sequence of vertices)
    Area(Polygon),
}

impl Geometry {
    /// Whether every coordinate passes [`is_geographic`].
    #[must_use]
    pub fn is_geographic(&self) -> bool {
        match self {
            Self::None => true,
            Self::Point(p) => is_geographic(p.0),
            Self::Soundings(soundings) => soundings.iter().all(|(p, _)| is_geographic(p.0)),
            Self::Line(line) => line.coords().all(|c| is_geographic(*c)),
            Self::Area(area) => polygon_is_geographic(area),
        }
    }
}

/// Whether `c` can be a WGS84 `[lon, lat]` position: latitude within ±90°,
/// longitude within ±360° (eastings carried past the antimeridian
/// included). Non-finite coordinates fail.
///
/// Decoders pass malformed coordinates through — a corrupt scale factor or
/// raw `_XY` value can put a vertex at 1e300° — and geo's boolean
/// operations panic on any coordinate beyond 2^500 or non-finite, so
/// geometry failing this must not reach them.
#[must_use]
pub fn is_geographic(c: Coord) -> bool {
    // NaN fails both comparisons.
    c.x.abs() <= 360.0 && c.y.abs() <= 90.0
}

/// Whether every coordinate of every ring of `polygon` passes
/// [`is_geographic`].
#[must_use]
pub fn polygon_is_geographic(polygon: &Polygon) -> bool {
    std::iter::once(polygon.exterior())
        .chain(polygon.interiors())
        .flat_map(LineString::coords)
        .all(|c| is_geographic(*c))
}

#[derive(Debug, Clone)]
pub struct Feature {
    pub type_code: u16,
    pub id: u16,
    /// `GEO_POINT`=0, `GEO_LINE`=1, `GEO_AREA`=2, `GEO_META`=3 (matches `OpenCPN` `GeoPrim_t`).
    pub primitive: u8,
    pub attributes: Vec<Attribute>,
    pub geometry: Geometry,
}

// ── Cell ─────────────────────────────────────────────────────────────────────

/// A parsed S-57 navigational chart cell ready for tile encoding.
///
/// Common intermediate type between chart parsers (OESU, native S-57, …)
/// and consumers (tile writer, style generator, …).  Parsers produce it;
/// consumers read it.
#[derive(Debug)]
pub struct S57Cell {
    pub name: String,
    pub native_scale: u32,
    /// Geographic bounds `[west, south, east, north]` in WGS84 degrees.
    pub bounds: [f64; 4],
    pub features: Vec<Feature>,
    /// Coverage polygons in WGS84 `[lon, lat]` order.  A cell may have
    /// multiple disjoint coverage areas (outer `Vec`); each ring is a
    /// closed polygon (inner `Vec`).  Empty when no COVR record was present.
    pub coverage: MultiPolygon,
    pub source: String,
    pub text_descriptions: HashMap<String, String>,
    /// Most recent edition/update date — `HEADER_CELL_UPDATEDATE` if the
    /// cell has updates applied, else `HEADER_CELL_PUBLISHDATE`.
    /// [`EditionDate::unknown`] if neither header was present. Consumed by
    /// `quilt_tiler::tile_source::TileSource::tiebreak` to rank otherwise
    /// equally-zoom-fit tile candidates — not a general identity/ordering
    /// for this type, so `S57Cell` deliberately has no `Eq`/`Ord` impl.
    pub edition_date: EditionDate,
}

impl S57Cell {
    /// Drop the features and coverage areas with a coordinate failing
    /// [`is_geographic`], warning how many: a malformed record loses itself,
    /// not the cell, and never reaches the boolean operations.
    pub fn drop_non_geographic(&mut self) {
        let (features, coverage) = (self.features.len(), self.coverage.0.len());
        self.features.retain(|f| f.geometry.is_geographic());
        self.coverage.0.retain(polygon_is_geographic);
        let features = features - self.features.len();
        let coverage = coverage - self.coverage.0.len();
        if features + coverage > 0 {
            tracing::warn!(
                source = %self.source,
                features,
                coverage,
                "geometry off the globe, dropped"
            );
        }
    }
}

/// Run `f` under a thread-local subscriber; return its result and the
/// formatted (ANSI-free) log lines it emitted.
#[cfg(test)]
pub(crate) fn capture_logs<T>(f: impl FnOnce() -> T) -> (T, String) {
    #[derive(Clone, Default)]
    struct Capture(std::sync::Arc<std::sync::Mutex<Vec<u8>>>);
    impl std::io::Write for Capture {
        fn write(&mut self, buf: &[u8]) -> std::io::Result<usize> {
            self.0.lock().unwrap().extend_from_slice(buf);
            Ok(buf.len())
        }
        fn flush(&mut self) -> std::io::Result<()> {
            Ok(())
        }
    }
    let capture = Capture::default();
    let writer = capture.clone();
    let subscriber = tracing_subscriber::fmt()
        .with_writer(move || writer.clone())
        .with_ansi(false)
        .finish();
    let out = tracing::subscriber::with_default(subscriber, f);
    let bytes = capture.0.lock().unwrap().clone();
    (out, String::from_utf8(bytes).unwrap())
}

// ── Object-class and attribute code tables ───────────────────────────────────
// Auto-generated from OpenCPN s57objectclasses.csv and s57attributes.csv.

/// S-57 attribute value type, from the attribute catalogue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AttrType {
    /// `E`: one enumerated value — [`AttrValue::Int`].
    Enumerated,
    /// `L`: comma-separated enumerated values — [`AttrValue::Str`].
    List,
    /// `F`: real number — [`AttrValue::Double`].
    Float,
    /// `I`: integer — [`AttrValue::Int`].
    Integer,
    /// `A`: coded string — [`AttrValue::Str`].
    Coded,
    /// `S`: free text — [`AttrValue::Str`].
    FreeText,
}

pub static OBJECT_CLASSES: &[(u16, &str)] = &[
    (1, "ADMARE"),
    (2, "AIRARE"),
    (3, "ACHBRT"),
    (4, "ACHARE"),
    (5, "BCNCAR"),
    (6, "BCNISD"),
    (7, "BCNLAT"),
    (8, "BCNSAW"),
    (9, "BCNSPP"),
    (10, "BERTHS"),
    (11, "BRIDGE"),
    (12, "BUISGL"),
    (13, "BUAARE"),
    (14, "BOYCAR"),
    (15, "BOYINB"),
    (16, "BOYISD"),
    (17, "BOYLAT"),
    (18, "BOYSAW"),
    (19, "BOYSPP"),
    (20, "CBLARE"),
    (21, "CBLOHD"),
    (22, "CBLSUB"),
    (23, "CANALS"),
    (24, "CANBNK"),
    (25, "CTSARE"),
    (26, "CAUSWY"),
    (27, "CTNARE"),
    (28, "CHKPNT"),
    (29, "CGUSTA"),
    (30, "COALNE"),
    (31, "CONZNE"),
    (32, "COSARE"),
    (33, "CTRPNT"),
    (34, "CONVYR"),
    (35, "CRANES"),
    (36, "CURENT"),
    (37, "CUSZNE"),
    (38, "DAMCON"),
    (39, "DAYMAR"),
    (40, "DWRTCL"),
    (41, "DWRTPT"),
    (42, "DEPARE"),
    (43, "DEPCNT"),
    (44, "DISMAR"),
    (45, "DOCARE"),
    (46, "DRGARE"),
    (47, "DRYDOC"),
    (48, "DMPGRD"),
    (49, "DYKCON"),
    (50, "EXEZNE"),
    (51, "FAIRWY"),
    (52, "FNCLNE"),
    (53, "FERYRT"),
    (54, "FSHZNE"),
    (55, "FSHFAC"),
    (56, "FSHGRD"),
    (57, "FLODOC"),
    (58, "FOGSIG"),
    (59, "FORSTC"),
    (60, "FRPARE"),
    (61, "GATCON"),
    (62, "GRIDRN"),
    (63, "HRBARE"),
    (64, "HRBFAC"),
    (65, "HULKES"),
    (66, "ICEARE"),
    (67, "ICNARE"),
    (68, "ISTZNE"),
    (69, "LAKARE"),
    (70, "LAKSHR"),
    (71, "LNDARE"),
    (72, "LNDELV"),
    (73, "LNDRGN"),
    (74, "LNDMRK"),
    (75, "LIGHTS"),
    (76, "LITFLT"),
    (77, "LITVES"),
    (78, "LOCMAG"),
    (79, "LOKBSN"),
    (80, "LOGPON"),
    (81, "MAGVAR"),
    (82, "MARCUL"),
    (83, "MIPARE"),
    (84, "MORFAC"),
    (85, "NAVLNE"),
    (86, "OBSTRN"),
    (87, "OFSPLF"),
    (88, "OSPARE"),
    (89, "OILBAR"),
    (90, "PILPNT"),
    (91, "PILBOP"),
    (92, "PIPARE"),
    (93, "PIPOHD"),
    (94, "PIPSOL"),
    (95, "PONTON"),
    (96, "PRCARE"),
    (97, "PRDARE"),
    (98, "PYLONS"),
    (99, "RADLNE"),
    (100, "RADRNG"),
    (101, "RADRFL"),
    (102, "RADSTA"),
    (103, "RTPBCN"),
    (104, "RDOCAL"),
    (105, "RDOSTA"),
    (106, "RAILWY"),
    (107, "RAPIDS"),
    (108, "RCRTCL"),
    (109, "RECTRC"),
    (110, "RCTLPT"),
    (111, "RSCSTA"),
    (112, "RESARE"),
    (113, "RETRFL"),
    (114, "RIVERS"),
    (115, "RIVBNK"),
    (116, "ROADWY"),
    (117, "RUNWAY"),
    (118, "SNDWAV"),
    (119, "SEAARE"),
    (120, "SPLARE"),
    (121, "SBDARE"),
    (122, "SLCONS"),
    (123, "SISTAT"),
    (124, "SISTAW"),
    (125, "SILTNK"),
    (126, "SLOTOP"),
    (127, "SLOGRD"),
    (128, "SMCFAC"),
    (129, "SOUNDG"),
    (130, "SPRING"),
    (131, "SQUARE"),
    (132, "STSLNE"),
    (133, "SUBTLN"),
    (134, "SWPARE"),
    (135, "TESARE"),
    (135, "_texto"),
    (136, "TS_PRH"),
    (137, "TS_PNH"),
    (138, "TS_PAD"),
    (139, "TS_TIS"),
    (140, "T_HMON"),
    (141, "T_NHMN"),
    (142, "T_TIMS"),
    (143, "TIDEWY"),
    (144, "TOPMAR"),
    (145, "TSELNE"),
    (146, "TSSBND"),
    (147, "TSSCRS"),
    (148, "TSSLPT"),
    (149, "TSSRON"),
    (150, "TSEZNE"),
    (151, "TUNNEL"),
    (152, "TWRTPT"),
    (153, "UWTROC"),
    (154, "UNSARE"),
    (155, "VEGATN"),
    (156, "WATTUR"),
    (157, "WATFAL"),
    (158, "WEDKLP"),
    (159, "WRECKS"),
    (160, "TS_FEB"),
    (163, "NEWOBJ"),
    (300, "M_ACCY"),
    (301, "M_CSCL"),
    (302, "M_COVR"),
    (303, "M_HDAT"),
    (304, "M_HOPA"),
    (305, "M_NPUB"),
    (306, "M_NSYS"),
    (307, "M_PROD"),
    (308, "M_QUAL"),
    (309, "M_SDAT"),
    (310, "M_SREL"),
    (311, "M_UNIT"),
    (312, "M_VDAT"),
    (400, "C_AGGR"),
    (401, "C_ASSO"),
    (402, "C_STAC"),
    (500, "$AREAS"),
    (501, "$LINES"),
    (502, "$CSYMB"),
    (503, "$COMPS"),
    (504, "$TEXTS"),
    (1003, "ACHPNT"),
    (1012, "BUIREL"),
    (1027, "CHNWIR"),
    (1075, "_extgn"),
    (1083, "MONUMT"),
    (1144, "TOWERS"),
    (1159, "ZEMCNT"),
    (17000, "achbrt"),
    (17001, "achare"),
    (17002, "canbnk"),
    (17003, "depare"),
    (17004, "dismar"),
    (17005, "resare"),
    (17006, "rivbnk"),
    (17007, "sistat"),
    (17008, "sistaw"),
    (17009, "topmar"),
    (17010, "berths"),
    (17011, "bridge"),
    (17012, "cblohd"),
    (17013, "feryrt"),
    (17014, "hrbare"),
    (17015, "hrbfac"),
    (17016, "lokbsn"),
    (17017, "rdocal"),
    (17018, "m_nsys"),
    (17019, "curent"),
    (17020, "hulkes"),
    (17021, "ponton"),
    (17022, "m_sdat"),
    (17023, "m_vdat"),
    (17024, "pipohd"),
    (17025, "flodoc"),
    (17027, "chkpnt"),
    (17028, "bcnlat"),
    (17029, "boylat"),
    (17030, "cranes"),
    (17031, "gatcon"),
    (17032, "slcons"),
    (17033, "uwtroc"),
    (17034, "convyr"),
    (17050, "notmrk"),
    (17051, "wtwaxs"),
    (17052, "wtwprf"),
    (17053, "brgare"),
    (17054, "bunsta"),
    (17055, "comare"),
    (17056, "hrbbsn"),
    (17057, "lokare"),
    (17058, "lkbspt"),
    (17059, "prtare"),
    (17060, "bcnwtw"),
    (17061, "boywtw"),
    (17062, "refdmp"),
    (17063, "rtplpt"),
    (17064, "termnl"),
    (17065, "trnbsn"),
    (17066, "wtware"),
    (17067, "wtwgag"),
    (17068, "tisdge"),
    (17069, "vehtrf"),
    (17070, "excnst"),
    (18001, "lg_sdm"),
    (18002, "lg_vsp"),
    (22001, "ANNOTA"),
    (22009, "RESTRC"),
    (22010, "TRFLNE"),
    (22011, "GENNAV"),
];

pub static ATTRIBUTES: &[(u16, &str, AttrType)] = &[
    (1, "AGENCY", AttrType::Coded),
    (2, "BCNSHP", AttrType::Enumerated),
    (3, "BUISHP", AttrType::Enumerated),
    (4, "BOYSHP", AttrType::Enumerated),
    (5, "BURDEP", AttrType::Float),
    (6, "CALSGN", AttrType::FreeText),
    (7, "CATAIR", AttrType::List),
    (8, "CATACH", AttrType::List),
    (9, "CATBRG", AttrType::List),
    (10, "CATBUA", AttrType::Enumerated),
    (11, "CATCBL", AttrType::Enumerated),
    (12, "CATCAN", AttrType::Enumerated),
    (13, "CATCAM", AttrType::Enumerated),
    (14, "CATCHP", AttrType::Enumerated),
    (15, "CATCOA", AttrType::Enumerated),
    (16, "CATCTR", AttrType::Enumerated),
    (17, "CATCON", AttrType::Enumerated),
    (18, "CATCOV", AttrType::Enumerated),
    (19, "CATCRN", AttrType::Enumerated),
    (20, "CATDAM", AttrType::Enumerated),
    (21, "CATDIS", AttrType::Enumerated),
    (22, "CATDOC", AttrType::Enumerated),
    (23, "CATDPG", AttrType::List),
    (24, "CATFNC", AttrType::Enumerated),
    (25, "CATFRY", AttrType::Enumerated),
    (26, "CATFIF", AttrType::Enumerated),
    (27, "CATFOG", AttrType::Enumerated),
    (28, "CATFOR", AttrType::Enumerated),
    (29, "CATGAT", AttrType::Enumerated),
    (30, "CATHAF", AttrType::List),
    (31, "CATHLK", AttrType::List),
    (32, "CATICE", AttrType::Enumerated),
    (33, "CATINB", AttrType::Enumerated),
    (34, "CATLND", AttrType::List),
    (35, "CATLMK", AttrType::List),
    (36, "CATLAM", AttrType::Enumerated),
    (37, "CATLIT", AttrType::List),
    (38, "CATMFA", AttrType::Enumerated),
    (39, "CATMPA", AttrType::List),
    (40, "CATMOR", AttrType::Enumerated),
    (41, "CATNAV", AttrType::Enumerated),
    (42, "CATOBS", AttrType::Enumerated),
    (43, "CATOFP", AttrType::List),
    (44, "CATOLB", AttrType::Enumerated),
    (45, "CATPLE", AttrType::Enumerated),
    (46, "CATPIL", AttrType::Enumerated),
    (47, "CATPIP", AttrType::List),
    (48, "CATPRA", AttrType::Enumerated),
    (49, "CATPYL", AttrType::Enumerated),
    (50, "CATQUA", AttrType::Enumerated),
    (51, "CATRAS", AttrType::Enumerated),
    (52, "CATRTB", AttrType::Enumerated),
    (53, "CATROS", AttrType::List),
    (54, "CATTRK", AttrType::Enumerated),
    (55, "CATRSC", AttrType::List),
    (56, "CATREA", AttrType::List),
    (57, "CATROD", AttrType::Enumerated),
    (58, "CATRUN", AttrType::Enumerated),
    (59, "CATSEA", AttrType::Enumerated),
    (60, "CATSLC", AttrType::Enumerated),
    (61, "CATSIT", AttrType::List),
    (62, "CATSIW", AttrType::List),
    (63, "CATSIL", AttrType::Enumerated),
    (64, "CATSLO", AttrType::Enumerated),
    (65, "CATSCF", AttrType::List),
    (66, "CATSPM", AttrType::List),
    (67, "CATTSS", AttrType::Enumerated),
    (68, "CATVEG", AttrType::List),
    (69, "CATWAT", AttrType::Enumerated),
    (70, "CATWED", AttrType::Enumerated),
    (71, "CATWRK", AttrType::Enumerated),
    (72, "CATZOC", AttrType::Enumerated),
    (73, "$SPACE", AttrType::Enumerated),
    (74, "$CHARS", AttrType::Coded),
    (75, "COLOUR", AttrType::List),
    (76, "COLPAT", AttrType::List),
    (77, "COMCHA", AttrType::Coded),
    (78, "$CSIZE", AttrType::Float),
    (79, "CPDATE", AttrType::Coded),
    (80, "CSCALE", AttrType::Integer),
    (81, "CONDTN", AttrType::Enumerated),
    (82, "CONRAD", AttrType::Enumerated),
    (83, "CONVIS", AttrType::Enumerated),
    (84, "CURVEL", AttrType::Float),
    (85, "DATEND", AttrType::Coded),
    (86, "DATSTA", AttrType::Coded),
    (87, "DRVAL1", AttrType::Float),
    (88, "DRVAL2", AttrType::Float),
    (89, "DUNITS", AttrType::Enumerated),
    (90, "ELEVAT", AttrType::Float),
    (91, "ESTRNG", AttrType::Float),
    (92, "EXCLIT", AttrType::Enumerated),
    (93, "EXPSOU", AttrType::Enumerated),
    (94, "FUNCTN", AttrType::List),
    (95, "HEIGHT", AttrType::Float),
    (96, "HUNITS", AttrType::Enumerated),
    (97, "HORACC", AttrType::Float),
    (98, "HORCLR", AttrType::Float),
    (99, "HORLEN", AttrType::Float),
    (100, "HORWID", AttrType::Float),
    (101, "ICEFAC", AttrType::Float),
    (102, "INFORM", AttrType::FreeText),
    (103, "JRSDTN", AttrType::Enumerated),
    (104, "$JUSTH", AttrType::Enumerated),
    (105, "$JUSTV", AttrType::Enumerated),
    (106, "LIFCAP", AttrType::Float),
    (107, "LITCHR", AttrType::Enumerated),
    (108, "LITVIS", AttrType::List),
    (109, "MARSYS", AttrType::Enumerated),
    (110, "MLTYLT", AttrType::Integer),
    (111, "NATION", AttrType::Coded),
    (112, "NATCON", AttrType::List),
    (113, "NATSUR", AttrType::List),
    (114, "NATQUA", AttrType::List),
    (115, "NMDATE", AttrType::Coded),
    (116, "OBJNAM", AttrType::FreeText),
    (117, "ORIENT", AttrType::Float),
    (118, "PEREND", AttrType::Coded),
    (119, "PERSTA", AttrType::Coded),
    (120, "PICREP", AttrType::FreeText),
    (121, "PILDST", AttrType::FreeText),
    (122, "PRCTRY", AttrType::Coded),
    (123, "PRODCT", AttrType::List),
    (124, "PUBREF", AttrType::FreeText),
    (125, "QUASOU", AttrType::List),
    (126, "RADWAL", AttrType::Coded),
    (127, "RADIUS", AttrType::Float),
    (128, "RECDAT", AttrType::Coded),
    (129, "RECIND", AttrType::Coded),
    (130, "RYRMGV", AttrType::Coded),
    (131, "RESTRN", AttrType::List),
    (132, "SCAMAX", AttrType::Integer),
    (133, "SCAMIN", AttrType::Integer),
    (134, "SCVAL1", AttrType::Integer),
    (135, "SCVAL2", AttrType::Integer),
    (136, "SECTR1", AttrType::Float),
    (137, "SECTR2", AttrType::Float),
    (138, "SHIPAM", AttrType::Coded),
    (139, "SIGFRQ", AttrType::Integer),
    (140, "SIGGEN", AttrType::Enumerated),
    (141, "SIGGRP", AttrType::Coded),
    (142, "SIGPER", AttrType::Float),
    (143, "SIGSEQ", AttrType::Coded),
    (144, "SOUACC", AttrType::Float),
    (145, "SDISMX", AttrType::Integer),
    (146, "SDISMN", AttrType::Integer),
    (147, "SORDAT", AttrType::Coded),
    (148, "SORIND", AttrType::Coded),
    (149, "STATUS", AttrType::List),
    (150, "SURATH", AttrType::FreeText),
    (151, "SUREND", AttrType::Coded),
    (152, "SURSTA", AttrType::Coded),
    (153, "SURTYP", AttrType::List),
    (154, "$SCALE", AttrType::Float),
    (155, "$SCODE", AttrType::Coded),
    (156, "TECSOU", AttrType::List),
    (157, "$TXSTR", AttrType::FreeText),
    (158, "TXTDSC", AttrType::FreeText),
    (159, "TS_TSP", AttrType::Coded),
    (160, "TS_TSV", AttrType::Coded),
    (161, "T_ACWL", AttrType::Enumerated),
    (162, "T_HWLW", AttrType::Coded),
    (163, "T_MTOD", AttrType::Enumerated),
    (164, "T_THDF", AttrType::Coded),
    (165, "T_TINT", AttrType::Integer),
    (166, "T_TSVL", AttrType::Coded),
    (167, "T_VAHC", AttrType::Coded),
    (168, "TIMEND", AttrType::Coded),
    (169, "TIMSTA", AttrType::Coded),
    (170, "$TINTS", AttrType::Enumerated),
    (171, "TOPSHP", AttrType::Enumerated),
    (172, "TRAFIC", AttrType::Enumerated),
    (173, "VALACM", AttrType::Float),
    (174, "VALDCO", AttrType::Float),
    (175, "VALLMA", AttrType::Float),
    (176, "VALMAG", AttrType::Float),
    (177, "VALMXR", AttrType::Float),
    (178, "VALNMR", AttrType::Float),
    (179, "VALSOU", AttrType::Float),
    (180, "VERACC", AttrType::Float),
    (181, "VERCLR", AttrType::Float),
    (182, "VERCCL", AttrType::Float),
    (183, "VERCOP", AttrType::Float),
    (184, "VERCSA", AttrType::Float),
    (185, "VERDAT", AttrType::Enumerated),
    (186, "VERLEN", AttrType::Float),
    (187, "WATLEV", AttrType::Enumerated),
    (188, "CAT_TS", AttrType::Enumerated),
    (189, "PUNITS", AttrType::Enumerated),
    (190, "CLSDEF", AttrType::FreeText),
    (191, "CLSNAM", AttrType::FreeText),
    (192, "SYMINS", AttrType::FreeText),
    (300, "NINFOM", AttrType::FreeText),
    (301, "NOBJNM", AttrType::FreeText),
    (302, "NPLDST", AttrType::FreeText),
    (303, "$NTXST", AttrType::FreeText),
    (304, "NTXTDS", AttrType::FreeText),
    (400, "HORDAT", AttrType::Enumerated),
    (401, "POSACC", AttrType::Float),
    (402, "QUAPOS", AttrType::Enumerated),
    (17000, "catach", AttrType::List),
    (17001, "catdis", AttrType::Enumerated),
    (17002, "catsit", AttrType::List),
    (17003, "catsiw", AttrType::List),
    (17004, "restrn", AttrType::List),
    (17005, "verdat", AttrType::Enumerated),
    (17006, "catbrg", AttrType::List),
    (17007, "catfry", AttrType::Enumerated),
    (17008, "cathaf", AttrType::List),
    (17009, "marsys", AttrType::Enumerated),
    (17010, "catchp", AttrType::List),
    (17011, "catlam", AttrType::Enumerated),
    (17012, "catslc", AttrType::Enumerated),
    (17050, "addmrk", AttrType::List),
    (17051, "catbnk", AttrType::Enumerated),
    (17052, "catnmk", AttrType::Enumerated),
    (17055, "clsdng", AttrType::Enumerated),
    (17056, "dirimp", AttrType::List),
    (17057, "disbk1", AttrType::Float),
    (17058, "disbk2", AttrType::Float),
    (17059, "disipu", AttrType::Float),
    (17060, "disipd", AttrType::Float),
    (17061, "eleva1", AttrType::Float),
    (17062, "eleva2", AttrType::Float),
    (17063, "fnctnm", AttrType::Enumerated),
    (17064, "wtwdis", AttrType::Float),
    (17065, "bunves", AttrType::Enumerated),
    (17066, "catbrt", AttrType::List),
    (17067, "catbun", AttrType::List),
    (17068, "catccl", AttrType::List),
    (17069, "catcom", AttrType::List),
    (17070, "cathbr", AttrType::List),
    (17071, "catrfd", AttrType::List),
    (17072, "cattml", AttrType::List),
    (17073, "comctn", AttrType::FreeText),
    (17074, "horcll", AttrType::Float),
    (17075, "horclw", AttrType::Float),
    (17076, "trshgd", AttrType::List),
    (17077, "unlocd", AttrType::FreeText),
    (17078, "catgag", AttrType::List),
    (17080, "higwat", AttrType::Float),
    (17081, "hignam", AttrType::FreeText),
    (17082, "lowwat", AttrType::Float),
    (17083, "lownam", AttrType::FreeText),
    (17084, "meawat", AttrType::Float),
    (17085, "meanam", AttrType::FreeText),
    (17086, "othwat", AttrType::Float),
    (17087, "othnam", AttrType::FreeText),
    (17088, "reflev", AttrType::Enumerated),
    (17089, "sdrlev", AttrType::FreeText),
    (17090, "vcrlev", AttrType::FreeText),
    (17091, "catvtr", AttrType::List),
    (17092, "cattab", AttrType::Enumerated),
    (17093, "schref", AttrType::FreeText),
    (17094, "useshp", AttrType::Enumerated),
    (17095, "curvhw", AttrType::Float),
    (17096, "curvlw", AttrType::Float),
    (17097, "curvmw", AttrType::Float),
    (17098, "curvow", AttrType::Float),
    (17099, "aptref", AttrType::FreeText),
    (17100, "catexs", AttrType::Enumerated),
    (17101, "catcbl", AttrType::Enumerated),
    (17102, "cathlk", AttrType::List),
    (17103, "hunits", AttrType::Enumerated),
    (17104, "watlev", AttrType::Enumerated),
    (17112, "catwwm", AttrType::Enumerated),
    (18001, "lg_spd", AttrType::Float),
    (18002, "lg_spr", AttrType::List),
    (18003, "lg_bme", AttrType::Float),
    (18004, "lg_lgs", AttrType::Float),
    (18005, "lg_drt", AttrType::Float),
    (18006, "lg_wdp", AttrType::Float),
    (18007, "lg_wdu", AttrType::Enumerated),
    (18008, "lg_rel", AttrType::List),
    (18009, "lg_fnc", AttrType::List),
    (18010, "lg_des", AttrType::FreeText),
    (18011, "lg_pbr", AttrType::FreeText),
    (18012, "lc_csi", AttrType::List),
    (18013, "lc_cse", AttrType::List),
    (18014, "lc_asi", AttrType::List),
    (18015, "lc_ase", AttrType::List),
    (18016, "lc_cci", AttrType::List),
    (18017, "lc_cce", AttrType::List),
    (18018, "lc_bm1", AttrType::Float),
    (18019, "lc_bm2", AttrType::Float),
    (18020, "lc_lg1", AttrType::Float),
    (18021, "lc_lg2", AttrType::Float),
    (18022, "lc_dr1", AttrType::Float),
    (18023, "lc_dr2", AttrType::Float),
    (18024, "lc_sp1", AttrType::Float),
    (18025, "lc_sp2", AttrType::Float),
    (18026, "lc_wd1", AttrType::Float),
    (18027, "lc_wd2", AttrType::Float),
    (22031, "ANATR1", AttrType::FreeText),
    (22032, "ANATR2", AttrType::FreeText),
    (22033, "ANATR3", AttrType::FreeText),
    (22034, "ANATR4", AttrType::FreeText),
    (22035, "ANATR5", AttrType::FreeText),
    (22036, "ANATR6", AttrType::FreeText),
    (22037, "ANATR7", AttrType::FreeText),
    (22038, "ANATR8", AttrType::FreeText),
    (22039, "ANATR9", AttrType::FreeText),
    (22040, "ANATRA", AttrType::FreeText),
    (22076, "ANTXT1", AttrType::FreeText),
    (22135, "ANLYR1", AttrType::FreeText),
    (22227, "NEWTY1", AttrType::FreeText),
    (33066, "shptyp", AttrType::Enumerated),
    (40000, "updmsg", AttrType::FreeText),
    (50000, "catgeo", AttrType::Enumerated),
];

#[must_use]
pub fn object_acronym(code: u16) -> Option<&'static str> {
    OBJECT_CLASSES
        .iter()
        .find(|(c, _)| *c == code)
        .map(|(_, a)| *a)
}

#[must_use]
pub fn attribute_acronym(code: u16) -> Option<&'static str> {
    ATTRIBUTES
        .iter()
        .find(|(c, ..)| *c == code)
        .map(|(_, a, _)| *a)
}

/// Object-class code for an acronym such as `"DEPARE"`.
#[must_use]
pub fn object_code(acronym: &str) -> Option<u16> {
    OBJECT_CLASSES
        .iter()
        .find(|(_, a)| *a == acronym)
        .map(|(c, _)| *c)
}

/// Attribute code and catalogue type for an acronym such as `"DRVAL1"`.
#[must_use]
pub fn attribute(acronym: &str) -> Option<(u16, AttrType)> {
    ATTRIBUTES
        .iter()
        .find(|(_, a, _)| *a == acronym)
        .map(|&(c, _, t)| (c, t))
}

#[cfg(test)]
mod tests {
    use super::*;
    use geo_types::coord;

    fn square(x0: f64, y0: f64, size: f64) -> LineString {
        LineString::from(vec![
            (x0, y0),
            (x0 + size, y0),
            (x0 + size, y0 + size),
            (x0, y0 + size),
            (x0, y0),
        ])
    }

    #[test]
    fn coordinates_on_the_globe_are_geographic() {
        for (x, y) in [(0.0, 0.0), (-360.0, -90.0), (360.0, 90.0), (179.9, 56.0)] {
            assert!(is_geographic(coord! { x: x, y: y }), "({x}, {y})");
        }
        for (x, y) in [
            (1e200, 56.0),
            (10.0, -1e200),
            (360.5, 0.0),
            (0.0, 90.5),
            (f64::NAN, 0.0),
            (0.0, f64::INFINITY),
            (f64::NEG_INFINITY, 0.0),
        ] {
            assert!(!is_geographic(coord! { x: x, y: y }), "({x}, {y})");
        }
    }

    #[test]
    fn drop_non_geographic_keeps_only_geometry_on_the_globe() {
        let feature = |geometry| Feature {
            type_code: 42,
            id: 0,
            primitive: 2,
            attributes: Vec::new(),
            geometry,
        };
        let good = Polygon::new(square(10.0, 56.0, 1.0), vec![]);
        // Off the globe only in a hole: every ring counts.
        let bad_hole = Polygon::new(square(10.0, 56.0, 1.0), vec![square(1e200, 56.2, 0.1)]);
        let mut cell = S57Cell {
            name: "C".into(),
            native_scale: 50_000,
            bounds: [10.0, 56.0, 11.0, 57.0],
            features: vec![
                feature(Geometry::Area(good.clone())),
                feature(Geometry::Area(bad_hole.clone())),
                feature(Geometry::Line(square(f64::NAN, 56.0, 1.0))),
                feature(Geometry::Point(Point::new(10.5, f64::INFINITY))),
                feature(Geometry::Soundings(vec![
                    (Point::new(10.5, 56.5), 3.0),
                    (Point::new(1e300, 56.5), 3.0),
                ])),
                feature(Geometry::Point(Point::new(10.5, 56.5))),
                feature(Geometry::None),
            ],
            coverage: MultiPolygon::new(vec![good.clone(), bad_hole]),
            source: "c.oesu".into(),
            text_descriptions: HashMap::new(),
            edition_date: EditionDate::unknown(),
        };
        cell.drop_non_geographic();
        let kept: Vec<_> = cell
            .features
            .iter()
            .map(|f| match &f.geometry {
                Geometry::Area(_) => "area",
                Geometry::Point(_) => "point",
                Geometry::None => "none",
                Geometry::Line(_) | Geometry::Soundings(_) => "dropped kind",
            })
            .collect();
        assert_eq!(kept, ["area", "point", "none"]);
        assert_eq!(cell.coverage.0, vec![good]);
    }

    /// The warning counts what was dropped of each kind, and only appears
    /// when something was.
    #[test]
    fn drop_non_geographic_warns_with_what_it_dropped() {
        let feature = |geometry| Feature {
            type_code: 42,
            id: 0,
            primitive: 1,
            attributes: Vec::new(),
            geometry,
        };
        let good = Polygon::new(square(10.0, 56.0, 1.0), vec![]);
        let bad = Polygon::new(square(1e200, 56.0, 1.0), vec![]);
        let (on, off) = (Point::new(10.5, 56.5), Point::new(f64::NAN, 56.5));
        // (features, coverage, expected warning)
        let cases = [
            (vec![on, on], vec![good.clone()], None),
            (
                vec![on, off],
                vec![good.clone()],
                Some("features=1 coverage=0"),
            ),
            (
                vec![on],
                vec![good.clone(), bad.clone()],
                Some("features=0 coverage=1"),
            ),
            (
                vec![off, off, on],
                vec![bad, good],
                Some("features=2 coverage=1"),
            ),
        ];
        for (points, coverage, expected) in cases {
            let mut cell = S57Cell {
                name: "C".into(),
                native_scale: 50_000,
                bounds: [10.0, 56.0, 11.0, 57.0],
                features: points
                    .into_iter()
                    .map(|p| feature(Geometry::Point(p)))
                    .collect(),
                coverage: MultiPolygon::new(coverage),
                source: "c.oesu".into(),
                text_descriptions: HashMap::new(),
                edition_date: EditionDate::unknown(),
            };
            let ((), logs) = crate::capture_logs(|| cell.drop_non_geographic());
            match expected {
                None => assert!(!logs.contains("off the globe"), "{logs}"),
                Some(counts) => {
                    assert!(logs.contains("geometry off the globe, dropped"), "{logs}");
                    assert!(logs.contains(counts), "{counts}: {logs}");
                }
            }
        }
    }
}
