// The field layouts of the XT schemas by node type: derived from the published XT Format
// Reference's lists and the schemas embedded in sample files of V19, V26 and V28, then written
// out by a script. The tables are the source: edit them here (each node type commented).
use super::{Count::*, Field};

/// The effective fields of SCH_13006 (the base of embedded schemas) by node type.
pub(crate) fn base(t: u16) -> Option<&'static [Field]> {
    Some(match t {
        // ASSEMBLY
        10 => &[
            Field {
                name: "highest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attribute_chains",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "res_size",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "res_linear",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ref_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "sub_instance",
                code: b'p',
                count: Scalar,
            },
        ],
        // INSTANCE
        11 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "part",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "transform",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "assembly",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next_in_part",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "prev_in_part",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next_of_part",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "prev_of_part",
                code: b'p',
                count: Scalar,
            },
        ],
        // BODY
        12 => &[
            Field {
                name: "highest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attribute_chains",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "res_size",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "res_linear",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ref_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "deleted_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "nom_geom_state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "region",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "edge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "vertex",
                code: b'p',
                count: Scalar,
            },
        ],
        // SHELL
        13 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "face",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "edge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "vertex",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "region",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "front_face",
                code: b'p',
                count: Scalar,
            },
        ],
        // FACE
        14 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "tolerance",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "loop",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "next_on_surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous_on_surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next_front",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous_front",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "front_shell",
                code: b'p',
                count: Scalar,
            },
        ],
        // LOOP
        15 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "halfedge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "face",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
        ],
        // EDGE
        16 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "tolerance",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "halfedge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next_on_curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous_on_curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
        ],
        // HALFEDGE
        17 => &[
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "loop",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "forward",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "backward",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "vertex",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "other",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "edge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next_at_vx",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
        ],
        // VERTEX
        18 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "halfedge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "tolerance",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
        ],
        // REGION
        19 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'c',
                count: Scalar,
            },
        ],
        // POINT
        29 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "pvec",
                code: b'v',
                count: Scalar,
            },
        ],
        // LINE
        30 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "pvec",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "direction",
                code: b'v',
                count: Scalar,
            },
        ],
        // CIRCLE
        31 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "centre",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "normal",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "x_axis",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "radius",
                code: b'f',
                count: Scalar,
            },
        ],
        // ELLIPSE
        32 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "centre",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "normal",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "x_axis",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "major_radius",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "minor_radius",
                code: b'f',
                count: Scalar,
            },
        ],
        // INTERSECTION
        38 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Array(2),
            },
            Field {
                name: "chart",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "start",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "end",
                code: b'p',
                count: Scalar,
            },
        ],
        // CHART
        40 => &[
            Field {
                name: "base_parameter",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "base_scale",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "chart_count",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "chordal_error",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "angular_error",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "parameter_error",
                code: b'f',
                count: Array(2),
            },
            Field {
                name: "hvec",
                code: b'h',
                count: Var,
            },
        ],
        // LIMIT
        41 => &[
            Field {
                name: "type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "hvec",
                code: b'h',
                count: Var,
            },
        ],
        // BSPLINE_VERTICES
        45 => &[Field {
            name: "vertices",
            code: b'f',
            count: Var,
        }],
        // PLANE
        50 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "pvec",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "normal",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "x_axis",
                code: b'v',
                count: Scalar,
            },
        ],
        // CYLINDER
        51 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "pvec",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "axis",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "radius",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "x_axis",
                code: b'v',
                count: Scalar,
            },
        ],
        // CONE
        52 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "pvec",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "axis",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "radius",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "sin_half_angle",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "cos_half_angle",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "x_axis",
                code: b'v',
                count: Scalar,
            },
        ],
        // SPHERE
        53 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "centre",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "radius",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "axis",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "x_axis",
                code: b'v',
                count: Scalar,
            },
        ],
        // TORUS
        54 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "centre",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "axis",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "major_radius",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "minor_radius",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "x_axis",
                code: b'v',
                count: Scalar,
            },
        ],
        // BLENDED_EDGE
        56 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "blend_type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Array(2),
            },
            Field {
                name: "spine",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "range",
                code: b'f',
                count: Array(2),
            },
            Field {
                name: "thumb_weight",
                code: b'f',
                count: Array(2),
            },
            Field {
                name: "boundary",
                code: b'p',
                count: Array(2),
            },
            Field {
                name: "start",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "end",
                code: b'p',
                count: Scalar,
            },
        ],
        // BLEND_BOUND
        59 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "boundary",
                code: b'n',
                count: Scalar,
            },
            Field {
                name: "blend",
                code: b'p',
                count: Scalar,
            },
        ],
        // OFFSET_SURF
        60 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "check",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "true_offset",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "offset",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "scale",
                code: b'f',
                count: Scalar,
            },
        ],
        // SWEPT_SURF
        67 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "section",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sweep",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "scale",
                code: b'f',
                count: Scalar,
            },
        ],
        // SPUN_SURF
        68 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "profile",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "base",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "axis",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "start",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "end",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "start_param",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "end_param",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "x_axis",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "scale",
                code: b'f',
                count: Scalar,
            },
        ],
        // LIST
        70 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "deleted_a",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "list_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "block_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "deleted_b",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "list_block",
                code: b'p',
                count: Scalar,
            },
        ],
        // POINTER_LIS_BLOCK
        74 => &[
            Field {
                name: "n_entries",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "next_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "entries",
                code: b'p',
                count: Var,
            },
        ],
        // ATT_DEF_ID
        79 => &[Field {
            name: "string",
            code: b'c',
            count: Var,
        }],
        // ATTRIB_DEF
        80 => &[
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "identifier",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "actions",
                code: b'u',
                count: Array(8),
            },
            Field {
                name: "field_names",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "legal_owners",
                code: b'l',
                count: Array(14),
            },
            Field {
                name: "fields",
                code: b'u',
                count: Var,
            },
        ],
        // ATTRIBUTE
        81 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "definition",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next_of_type",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous_of_type",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "fields",
                code: b'p',
                count: Var,
            },
        ],
        // INT_VALUES
        82 => &[Field {
            name: "values",
            code: b'd',
            count: Var,
        }],
        // REAL_VALUES
        83 => &[Field {
            name: "values",
            code: b'f',
            count: Var,
        }],
        // CHAR_VALUES
        84 => &[Field {
            name: "values",
            code: b'c',
            count: Var,
        }],
        // POINT_VALUES
        85 => &[Field {
            name: "values",
            code: b'v',
            count: Var,
        }],
        // VECTOR_VALUES
        86 => &[Field {
            name: "values",
            code: b'v',
            count: Var,
        }],
        // AXIS_VALUES
        87 => &[Field {
            name: "values",
            code: b'v',
            count: Var,
        }],
        // TAG_VALUES
        88 => &[Field {
            name: "values",
            code: b't',
            count: Var,
        }],
        // DIRECTION_VALUES
        89 => &[Field {
            name: "values",
            code: b'v',
            count: Var,
        }],
        // FEATURE
        90 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "first_member",
                code: b'p',
                count: Scalar,
            },
        ],
        // MEMBER_OF_FEATURE
        91 => &[
            Field {
                name: "dummy_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "owning_feature",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next_member",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous_member",
                code: b'p',
                count: Scalar,
            },
        ],
        // UNICODE_VALUES
        98 => &[Field {
            name: "values",
            code: b'w',
            count: Var,
        }],
        // FIELD_NAMES
        99 => &[Field {
            name: "names",
            code: b'p',
            count: Var,
        }],
        // TRANSFORM
        100 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "rotation_matrix",
                code: b'f',
                count: Array(9),
            },
            Field {
                name: "translation_vector",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "scale",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "flag",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "perspective_vector",
                code: b'v',
                count: Scalar,
            },
        ],
        // WORLD
        101 => &[
            Field {
                name: "assembly",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attribute",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "transform",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "lattice",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "mesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "polyline",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "alive",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "attrib_def",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attdef_list",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "highest_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "current_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "schema_embedding_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "mesh_offset_data",
                code: b'p',
                count: Scalar,
            },
        ],
        // KEY
        102 => &[Field {
            name: "char",
            code: b'c',
            count: Var,
        }],
        // PE_SURF
        120 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "data",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "tf",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "internal_geom",
                code: b'p',
                count: Var,
            },
        ],
        // INT_PE_DATA
        121 => &[
            Field {
                name: "geom_type",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "real_array",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "int_array",
                code: b'p',
                count: Scalar,
            },
        ],
        // EXT_PE_DATA
        122 => &[
            Field {
                name: "key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "real_array",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "int_array",
                code: b'p',
                count: Scalar,
            },
        ],
        // B_SURFACE
        124 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "nurbs",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "data",
                code: b'p',
                count: Scalar,
            },
        ],
        // SURFACE_DATA
        125 => &[
            Field {
                name: "original_uint",
                code: b'i',
                count: Scalar,
            },
            Field {
                name: "original_vint",
                code: b'i',
                count: Scalar,
            },
            Field {
                name: "extended_uint",
                code: b'i',
                count: Scalar,
            },
            Field {
                name: "extended_vint",
                code: b'i',
                count: Scalar,
            },
            Field {
                name: "self_int",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "original_u_start",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "original_u_end",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "original_v_start",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "original_v_end",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "extended_u_start",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "extended_u_end",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "extended_v_start",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "extended_v_end",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "analytic_form_type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "swept_form_type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "spun_form_type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "blend_form_type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "analytic_form",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "swept_form",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "spun_form",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "blend_form",
                code: b'p',
                count: Scalar,
            },
        ],
        // NURBS_SURF
        126 => &[
            Field {
                name: "u_periodic",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "v_periodic",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "u_degree",
                code: b'n',
                count: Scalar,
            },
            Field {
                name: "v_degree",
                code: b'n',
                count: Scalar,
            },
            Field {
                name: "n_u_vertices",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "n_v_vertices",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "u_knot_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "v_knot_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "n_u_knots",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "n_v_knots",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "rational",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "u_closed",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "v_closed",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "surface_form",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "vertex_dim",
                code: b'n',
                count: Scalar,
            },
            Field {
                name: "bspline_vertices",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "u_knot_mult",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "v_knot_mult",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "u_knots",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "v_knots",
                code: b'p',
                count: Scalar,
            },
        ],
        // KNOT_MULT
        127 => &[Field {
            name: "mult",
            code: b'n',
            count: Var,
        }],
        // KNOT_SET
        128 => &[Field {
            name: "knots",
            code: b'f',
            count: Var,
        }],
        // PE_CURVE
        130 => &[
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "data",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "tf",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "internal_geom",
                code: b'p',
                count: Var,
            },
        ],
        // TRIMMED_CURVE
        133 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "basis_curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point_1",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "point_2",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "parm_1",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "parm_2",
                code: b'f',
                count: Scalar,
            },
        ],
        // B_CURVE
        134 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "nurbs",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "data",
                code: b'p',
                count: Scalar,
            },
        ],
        // CURVE_DATA
        135 => &[
            Field {
                name: "self_int",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "analytic_form",
                code: b'p',
                count: Scalar,
            },
        ],
        // NURBS_CURVE
        136 => &[
            Field {
                name: "degree",
                code: b'n',
                count: Scalar,
            },
            Field {
                name: "n_vertices",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "vertex_dim",
                code: b'n',
                count: Scalar,
            },
            Field {
                name: "n_knots",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "knot_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "periodic",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "closed",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "rational",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "curve_form",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "bspline_vertices",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "knot_mult",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "knots",
                code: b'p',
                count: Scalar,
            },
        ],
        // SP_CURVE
        137 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "b_curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "original",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "tolerance_to_original",
                code: b'f',
                count: Scalar,
            },
        ],
        // GEOMETRIC_OWNER
        141 => &[
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "shared_geometry",
                code: b'p',
                count: Scalar,
            },
        ],
        // HELIX_SU_FORM
        163 => &[
            Field {
                name: "axis_pt",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "axis_dir",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "hand",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "turns",
                code: b'i',
                count: Scalar,
            },
            Field {
                name: "pitch",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "gap",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "tol",
                code: b'f',
                count: Scalar,
            },
        ],
        // PART_XMT_BLOCK
        176 => &[
            Field {
                name: "n_entries",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "schema_embedding_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "mesh_offset_data",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "entries",
                code: b'p',
                count: Var,
            },
        ],
        // HELIX_CU_FORM
        184 => &[
            Field {
                name: "axis_pt",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "axis_dir",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "hand",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "turns",
                code: b'i',
                count: Scalar,
            },
            Field {
                name: "pitch",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "tol",
                code: b'f',
                count: Scalar,
            },
        ],
        // POLYLINE_DATA
        185 => &[
            Field {
                name: "n_pvecs",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "closed",
                code: b'I',
                count: Scalar,
            },
            Field {
                name: "base_parm",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "pvec",
                code: b'p',
                count: Scalar,
            },
        ],
        // PSM_MESH
        189 => &[
            Field {
                name: "precision",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "normal_pool",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "position_indices",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "normal_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "normal_indices",
                code: b'p',
                count: Scalar,
            },
        ],
        // INTEGER_TOOTH
        190 => &[Field {
            name: "values",
            code: b'd',
            count: Var,
        }],
        // INTEGER_COMB
        191 => &[
            Field {
                name: "encoding",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "n_integers",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "n_max_integers",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "n_bits_per_integer",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "shift",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "teeth",
                code: b'p',
                count: Var,
            },
        ],
        // VECTOR_TOOTH
        192 => &[Field {
            name: "values",
            code: b'f',
            count: Var,
        }],
        // VECTOR_COMB
        193 => &[
            Field {
                name: "encoding",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "n_vectors",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "n_max_vectors",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "shift",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "teeth",
                code: b'p',
                count: Var,
            },
        ],
        // POLYLINE
        200 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "data",
                code: b'p',
                count: Scalar,
            },
        ],
        // MESH
        201 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "mesh_box",
                code: b'b',
                count: Scalar,
            },
            Field {
                name: "transform",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "rcv_key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "rcv_index",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "psm_imesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "pff_imesh",
                code: b'p',
                count: Scalar,
            },
        ],
        // INTERSECTION_DATA
        204 => &[
            Field {
                name: "uv_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "values",
                code: b'f',
                count: Var,
            },
        ],
        // OFFSET_VALUES
        205 => &[Field {
            name: "values",
            code: b'd',
            count: Var,
        }],
        // MESH_OFFSET_DATA
        206 => &[
            Field {
                name: "mesh_index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "schema_data",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "schema_data_offset_high",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "schema_data_offset_low",
                code: b'd',
                count: Scalar,
            },
        ],
        // SCHEMA_CHAR_VALUES
        207 => &[Field {
            name: "values",
            code: b'c',
            count: Var,
        }],
        // NEW_NODE_MAP
        208 => &[
            Field {
                name: "exemplar_offset_high",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "exemplar_offset_low",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "node_type",
                code: b'n',
                count: Scalar,
            },
            Field {
                name: "vla_field_xmt_code",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "name",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "description",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "field_maps",
                code: b'p',
                count: Var,
            },
        ],
        // MOD_NODE_MAP
        209 => &[
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "exemplar_offset_high",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "exemplar_offset_low",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "node_type",
                code: b'n',
                count: Scalar,
            },
            Field {
                name: "vla_field_xmt_code",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "field_maps",
                code: b'p',
                count: Var,
            },
        ],
        // NEW_FIELD_MAP
        210 => &[
            Field {
                name: "name",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "ptr_class",
                code: b'n',
                count: Scalar,
            },
            Field {
                name: "n_elts",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'p',
                count: Scalar,
            },
        ],
        // SCHEMA_DATA
        211 => &[Field {
            name: "node_map",
            code: b'p',
            count: Scalar,
        }],
        // OLD_NODE_MAP
        212 => &[
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "exemplar_offset_high",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "exemplar_offset_low",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "node_type",
                code: b'n',
                count: Scalar,
            },
        ],
        // OLD_FIELD_MAP
        213 => &[Field {
            name: "base_index",
            code: b'u',
            count: Scalar,
        }],
        // REAL_TOOTH
        220 => &[Field {
            name: "values",
            code: b'd',
            count: Var,
        }],
        // REAL_COMB
        221 => &[
            Field {
                name: "encoding",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "max_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "shift",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "teeth",
                code: b'p',
                count: Var,
            },
        ],
        // LATTICE
        222 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_feature",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "data",
                code: b'p',
                count: Scalar,
            },
        ],
        // LATTICE_DATA_IRREGULAR
        223 => &[
            Field {
                name: "connectivity",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "positions",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "ball_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "ball_radius",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ball_radii",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "ball_rod_radii",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "ball_blend_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "ball_blend_size",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ball_blend_sizes",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "rod_term_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "rod_term_radius",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "rod_start_radii",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "rod_end_radii",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "rod_mid_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "rod_mid_radius",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "rod_mid_radii",
                code: b'p',
                count: Scalar,
            },
        ],
        // TRANSFORM_PRECISION
        229 => &[
            Field {
                name: "rotation_matrix",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "translation_vector",
                code: b'v',
                count: Scalar,
            },
        ],
        _ => return None,
    })
}

/// Files of V12 (no embedded schema): where they differ from the base.
pub(crate) fn v12(t: u16) -> Option<&'static [Field]> {
    Some(match t {
        // LIST
        70 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "list_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "block_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_index",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "deleted_c",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "notransmit",
                code: b'l',
                count: Scalar,
            },
        ],
        // ATTRIB_DEF
        80 => &[
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "identifier",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "actions",
                code: b'u',
                count: Array(8),
            },
            Field {
                name: "legal_owners",
                code: b'l',
                count: Array(13),
            },
            Field {
                name: "fields",
                code: b'u',
                count: Var,
            },
        ],
        _ => return base(t),
    })
}

/// Files of V10 and V11: where they differ from the base.
pub(crate) fn v10(t: u16) -> Option<&'static [Field]> {
    Some(match t {
        // HALFEDGE
        17 => &[
            Field {
                name: "loop",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "forward",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "backward",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "vertex",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "other",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "edge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next_at_vx",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
        ],
        // LIST
        70 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "list_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "block_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_index",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "deleted_c",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "notransmit",
                code: b'l',
                count: Scalar,
            },
        ],
        // ATTRIB_DEF
        80 => &[
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "identifier",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "actions",
                code: b'u',
                count: Array(8),
            },
            Field {
                name: "legal_owners",
                code: b'l',
                count: Array(13),
            },
            Field {
                name: "fields",
                code: b'u',
                count: Var,
            },
        ],
        _ => return base(t),
    })
}

/// Files of V9 and before: where they differ from the base.
pub(crate) fn v9(t: u16) -> Option<&'static [Field]> {
    Some(match t {
        // BODY
        12 => &[
            Field {
                name: "highest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attribute_chains",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "res_size",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "res_linear",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ref_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "deleted_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "region",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "edge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "vertex",
                code: b'p',
                count: Scalar,
            },
        ],
        // HALFEDGE
        17 => &[
            Field {
                name: "loop",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "forward",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "backward",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "vertex",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "other",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "edge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next_at_vx",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
        ],
        // LIST
        70 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "list_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "block_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_index",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "deleted_c",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "notransmit",
                code: b'l',
                count: Scalar,
            },
        ],
        // ATTRIB_DEF
        80 => &[
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "identifier",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "actions",
                code: b'u',
                count: Array(8),
            },
            Field {
                name: "legal_owners",
                code: b'l',
                count: Array(13),
            },
            Field {
                name: "fields",
                code: b'u',
                count: Var,
            },
        ],
        _ => return base(t),
    })
}

/// The layouts later schema versions use where they differ from the base, as files of those
/// versions with embedded schemas show them: (schema number, node type, fields).
pub(crate) const KNOWN: &[(u32, u16, &[Field])] = &[
    // BODY
    (
        19008,
        12,
        &[
            Field {
                name: "highest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attribute_chains",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "res_size",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "res_linear",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ref_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "deleted_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "nom_geom_state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "region",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "edge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "vertex",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "node_id_index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "schema_embedding_map",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // LIST
    (
        19008,
        70,
        &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "list_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "notransmit",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "block_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_index",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_block",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // POINTER_LIS_BLOCK
    (
        19008,
        74,
        &[
            Field {
                name: "n_entries",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "next_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "entries",
                code: b'p',
                count: Var,
            },
        ],
    ),
    // BODY
    (
        26105,
        12,
        &[
            Field {
                name: "highest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attribute_chains",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "res_size",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "res_linear",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ref_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "nom_geom_state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "region",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "edge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "vertex",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_mesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "node_id_index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "schema_embedding_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "child",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "lowest_node_id",
                code: b'd',
                count: Scalar,
            },
        ],
    ),
    // REGION
    (
        26105,
        19,
        &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // LIST
    (
        26105,
        70,
        &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "list_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "notransmit",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "block_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_index",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_block",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // POINTER_LIS_BLOCK
    (
        26105,
        74,
        &[
            Field {
                name: "n_entries",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "next_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "entries",
                code: b'p',
                count: Var,
            },
        ],
    ),
    // BODY
    (
        28002,
        12,
        &[
            Field {
                name: "highest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attribute_chains",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "res_size",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "res_linear",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ref_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "nom_geom_state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "region",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "edge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "vertex",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_mesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "node_id_index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "schema_embedding_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "child",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "lowest_node_id",
                code: b'd',
                count: Scalar,
            },
        ],
    ),
    // REGION
    (
        28002,
        19,
        &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // LIST
    (
        28002,
        70,
        &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "list_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "notransmit",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "block_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_index",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_block",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // POINTER_LIS_BLOCK
    (
        28002,
        74,
        &[
            Field {
                name: "n_entries",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "next_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "entries",
                code: b'p',
                count: Var,
            },
        ],
    ),
    // ASSEMBLY
    (
        28101,
        10,
        &[
            Field {
                name: "highest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attribute_chains",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "mesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "polyline",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "res_size",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "res_linear",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ref_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "sub_instance",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // BODY
    (
        28101,
        12,
        &[
            Field {
                name: "highest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attribute_chains",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "mesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "polyline",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "res_size",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "res_linear",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ref_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "nom_geom_state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_mesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_polyline",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "region",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "edge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "vertex",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "node_id_index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "schema_embedding_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "child",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "lowest_node_id",
                code: b'd',
                count: Scalar,
            },
        ],
    ),
    // REGION
    (
        28101,
        19,
        &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // LIMIT
    (
        28101,
        41,
        &[
            Field {
                name: "type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "term_use",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "hvec",
                code: b'h',
                count: Var,
            },
        ],
    ),
    // LIST
    (
        28101,
        70,
        &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "list_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "notransmit",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "block_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_index",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_block",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // POINTER_LIS_BLOCK
    (
        28101,
        74,
        &[
            Field {
                name: "n_entries",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "next_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "entries",
                code: b'p',
                count: Var,
            },
        ],
    ),
    // ASSEMBLY
    (
        31100,
        10,
        &[
            Field {
                name: "highest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attribute_chains",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "mesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "polyline",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "res_size",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "res_linear",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ref_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "sub_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "mesh_offset_data",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // BODY
    (
        31100,
        12,
        &[
            Field {
                name: "highest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attribute_chains",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "mesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "polyline",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "res_size",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "res_linear",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ref_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "nom_geom_state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_mesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_polyline",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "region",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "edge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "vertex",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "node_id_index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "schema_embedding_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "child",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "lowest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "mesh_offset_data",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // REGION
    (
        31100,
        19,
        &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // INTERSECTION
    (
        31100,
        38,
        &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Array(2),
            },
            Field {
                name: "chart",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "start",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "end",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "intersection_data",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // LIMIT
    (
        31100,
        41,
        &[
            Field {
                name: "type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "term_use",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "hvec",
                code: b'h',
                count: Var,
            },
        ],
    ),
    // LIST
    (
        31100,
        70,
        &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "list_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "notransmit",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "block_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_index",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_block",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // POINTER_LIS_BLOCK
    (
        31100,
        74,
        &[
            Field {
                name: "n_entries",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "next_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "entries",
                code: b'p',
                count: Var,
            },
        ],
    ),
    // BODY
    (
        32001,
        12,
        &[
            Field {
                name: "highest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attribute_chains",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "mesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "polyline",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "res_size",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "res_linear",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ref_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "nom_geom_state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_mesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_polyline",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "region",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "edge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "vertex",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "node_id_index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "schema_embedding_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "child",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "lowest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "mesh_offset_data",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
    // REGION
    (
        32001,
        19,
        &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
        ],
    ),
];

/// The reference's own lists (schema 34000) where they differ from the base.
pub(crate) fn v34(t: u16) -> Option<&'static [Field]> {
    Some(match t {
        // ASSEMBLY
        10 => &[
            Field {
                name: "highest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attribute_chains",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "lattice",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "mesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "polyline",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "res_size",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "res_linear",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ref_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "sub_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "mesh_offset_data",
                code: b'p',
                count: Scalar,
            },
        ],
        // BODY
        12 => &[
            Field {
                name: "highest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "attribute_chains",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "lattice",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "mesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "polyline",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "key",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "res_size",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "res_linear",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "ref_instance",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "nom_geom_state",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_surface",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_curve",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_point",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_mesh",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "boundary_polyline",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "region",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "edge",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "vertex",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "node_id_index_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "schema_embedding_map",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "child",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "lowest_node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "mesh_offset_data",
                code: b'p',
                count: Scalar,
            },
        ],
        // REGION
        19 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "body",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "shell",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
        ],
        // INTERSECTION
        38 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "attributes_features",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "geometric_owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "sense",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "surface",
                code: b'p',
                count: Array(2),
            },
            Field {
                name: "chart",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "start",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "end",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "intersection_data",
                code: b'p',
                count: Scalar,
            },
        ],
        // LIMIT
        41 => &[
            Field {
                name: "type",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "term_use",
                code: b'c',
                count: Scalar,
            },
            Field {
                name: "hvec",
                code: b'h',
                count: Var,
            },
        ],
        // LIST
        70 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "list_type",
                code: b'u',
                count: Scalar,
            },
            Field {
                name: "notransmit",
                code: b'l',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "block_length",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "size_of_entry",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_index",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "finger_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "list_block",
                code: b'p',
                count: Scalar,
            },
        ],
        // POINTER_LIS_BLOCK
        74 => &[
            Field {
                name: "n_entries",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "index_map_offset",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "next_block",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "entries",
                code: b'p',
                count: Var,
            },
        ],
        // TRANSFORM
        100 => &[
            Field {
                name: "node_id",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "owner",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "next",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "previous",
                code: b'p',
                count: Scalar,
            },
            Field {
                name: "rotation_matrix",
                code: b'f',
                count: Array(9),
            },
            Field {
                name: "translation_vector",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "scale",
                code: b'f',
                count: Scalar,
            },
            Field {
                name: "flag",
                code: b'd',
                count: Scalar,
            },
            Field {
                name: "perspective_vector",
                code: b'v',
                count: Scalar,
            },
            Field {
                name: "precision",
                code: b'p',
                count: Scalar,
            },
        ],
        _ => return base(t),
    })
}
