import os
from datetime import datetime
import pandas as pd
import plotly.graph_objects as go
from dash import Dash, html, dcc, Input, Output

BASE = os.path.dirname(os.path.abspath(__file__))
# Set CRF_DATA_DIR to the same folder used by the Webots controller.
# If it is not set, the dashboard reads CSV files beside this app.py file.
DATA_DIR = os.environ.get("CRF_DATA_DIR", BASE)
TELEMETRY_CSV = os.path.join(DATA_DIR, "crf_telemetry.csv")
EXPERIMENT_CSV = os.path.join(DATA_DIR, "experiment_results.csv")
TRIAL_OUTCOME_CSV = os.path.join(DATA_DIR, "trial_outcomes.csv")

BG = "#0b1120"
PANEL = "#151f32"
CYAN = "#00d4ff"
GREEN = "#00e096"
RED = "#ff5263"
AMBER = "#ffbd4a"
WHITE = "#e8eef8"
MUTED = "#8c9bb2"
GRID = "#26354d"

TELEMETRY_COLUMNS = [
    "time", "speed", "requested_steering", "applied_steering",
    "steering_error", "gyro_x", "gyro_y", "gyro_z",
    "expected_yaw_rate", "yaw_residual",
    "fault_detected", "recovery_active", "safe_state", "event"
]

NUMERIC_TELEMETRY_COLUMNS = [
    "time", "speed", "requested_steering", "applied_steering",
    "steering_error", "gyro_x", "gyro_y", "gyro_z",
    "expected_yaw_rate", "yaw_residual"
]
GYRO_COLUMNS = ["gyro_x", "gyro_y", "gyro_z"]
YAW_MODEL_COLUMNS = ["expected_yaw_rate", "yaw_residual"]

EXPERIMENT_COLUMNS = [
    "Trial", "Fault_Time", "Detection_Time", "Detection_Latency",
    "Recovery_Start", "Safe_State_Time", "Recovery_Duration",
    "Total_Response_Time", "Final_Speed", "Result"
]

TRIAL_OUTCOME_COLUMNS = [
    "Trial", "Fault_Time", "Detection_Time", "Detection_Latency",
    "Recovery_Start", "Safe_State_Time", "Recovery_Elapsed_Time",
    "Total_Elapsed_Time", "Final_Speed", "Result", "End_Time", "Notes"
]
TRIAL_OUTCOME_NUMERIC_COLUMNS = [
    "Trial", "Fault_Time", "Detection_Time", "Detection_Latency",
    "Recovery_Start", "Safe_State_Time", "Recovery_Elapsed_Time",
    "Total_Elapsed_Time", "Final_Speed", "End_Time"
]

app = Dash(__name__)
app.title = "CRF Research Dashboard"


def load_telemetry():
    if not os.path.exists(TELEMETRY_CSV):
        return pd.DataFrame(columns=TELEMETRY_COLUMNS)

    try:
        df = pd.read_csv(TELEMETRY_CSV)

        if df.empty:
            return pd.DataFrame(columns=TELEMETRY_COLUMNS)

        for col in TELEMETRY_COLUMNS:
            if col not in df.columns:
                if col == "event":
                    df[col] = "NORMAL"
                elif col in GYRO_COLUMNS or col in YAW_MODEL_COLUMNS:
                    # Older Phase I telemetry has no Gyro fields.
                    # Keep them missing rather than displaying false zero readings.
                    df[col] = float("nan")
                else:
                    df[col] = 0

        for col in NUMERIC_TELEMETRY_COLUMNS:
            df[col] = pd.to_numeric(df[col], errors="coerce")

        for col in ["fault_detected", "recovery_active", "safe_state"]:
            df[col] = df[col].astype(str).str.lower().isin(
                ["1", "true", "yes"]
            )

        df["event"] = df["event"].fillna("NORMAL").astype(str)
        return df

    except (OSError, ValueError, pd.errors.ParserError):
        return pd.DataFrame(columns=TELEMETRY_COLUMNS)


def load_experiments():
    if not os.path.exists(EXPERIMENT_CSV):
        return pd.DataFrame(columns=EXPERIMENT_COLUMNS)

    try:
        df = pd.read_csv(EXPERIMENT_CSV)

        if df.empty:
            return pd.DataFrame(columns=EXPERIMENT_COLUMNS)

        for col in EXPERIMENT_COLUMNS:
            if col not in df.columns:
                df[col] = "UNKNOWN" if col == "Result" else pd.NA

        for col in EXPERIMENT_COLUMNS:
            if col != "Result":
                df[col] = pd.to_numeric(df[col], errors="coerce")

        df["Result"] = df["Result"].fillna("UNKNOWN").astype(str).str.upper()

        return df.sort_values(
            "Trial", na_position="last"
        ).reset_index(drop=True)

    except (OSError, ValueError, pd.errors.ParserError):
        return pd.DataFrame(columns=EXPERIMENT_COLUMNS)


def load_trial_outcomes():
    """Load the Phase II all-attempt outcome ledger."""
    if not os.path.exists(TRIAL_OUTCOME_CSV):
        return pd.DataFrame(columns=TRIAL_OUTCOME_COLUMNS)

    try:
        df = pd.read_csv(TRIAL_OUTCOME_CSV)
        if df.empty:
            return pd.DataFrame(columns=TRIAL_OUTCOME_COLUMNS)

        for col in TRIAL_OUTCOME_COLUMNS:
            if col not in df.columns:
                df[col] = "UNKNOWN" if col in ("Result", "Notes") else pd.NA

        for col in TRIAL_OUTCOME_NUMERIC_COLUMNS:
            df[col] = pd.to_numeric(df[col], errors="coerce")

        df["Result"] = df["Result"].fillna("UNKNOWN").astype(str).str.upper()
        df["Notes"] = df["Notes"].fillna("").astype(str)
        return df.sort_values("Trial", na_position="last").reset_index(drop=True)

    except (OSError, ValueError, pd.errors.ParserError):
        return pd.DataFrame(columns=TRIAL_OUTCOME_COLUMNS)


def make_trial_outcome_table(df):
    if df.empty:
        return html.Div(
            "No Phase II fault-injection attempts have been recorded yet.",
            style={"color": MUTED, "padding": "16px"}
        )

    columns = [
        ("Trial", "Trial"),
        ("Detection_Latency", "Detection latency (s)"),
        ("Recovery_Elapsed_Time", "Recovery elapsed (s)"),
        ("Total_Elapsed_Time", "Total elapsed (s)"),
        ("Final_Speed", "Final speed (km/h)"),
        ("Result", "Outcome"),
        ("Notes", "Notes")
    ]

    header = html.Tr([
        html.Th(label, style={
            "textAlign": "left", "padding": "10px", "color": CYAN,
            "borderBottom": f"1px solid {GRID}", "whiteSpace": "nowrap"
        }) for _, label in columns
    ])

    status_colors = {
        "SUCCESS": GREEN,
        "FAULT_NOT_DETECTED": AMBER,
        "OPERATOR_INTERRUPTED": RED,
        "SIMULATION_INTERRUPTED": RED,
        "RECOVERY_TIMEOUT": RED
    }
    rows = []
    for _, row in df.iloc[::-1].iterrows():
        cells = []
        for key, _ in columns:
            value = row.get(key)
            if pd.isna(value):
                shown = "—"
            elif key == "Trial":
                shown = str(int(value))
            elif key in ("Result", "Notes"):
                shown = str(value)
            else:
                shown = f"{float(value):.3f}"
            color = status_colors.get(str(row.get("Result", "")).upper(), WHITE) if key == "Result" else WHITE
            cells.append(html.Td(shown, style={
                "padding": "9px", "borderBottom": f"1px solid {GRID}",
                "color": color, "whiteSpace": "nowrap", "maxWidth": "360px"
            }))
        rows.append(html.Tr(cells))

    return html.Div(
        html.Table([html.Thead(header), html.Tbody(rows)], style={
            "width": "100%", "borderCollapse": "collapse", "fontSize": "12px"
        }),
        style={
            "overflowX": "auto", "background": PANEL,
            "borderRadius": "10px", "padding": "8px 14px"
        }
    )


def card(title, value, color=CYAN, subtitle=None):
    children = [
        html.Div(title, style={
            "color": MUTED,
            "fontSize": "12px",
            "letterSpacing": "0.5px"
        }),
        html.H2(value, style={
            "color": color,
            "margin": "10px 0 0 0",
            "fontSize": "25px"
        })
    ]

    if subtitle:
        children.append(
            html.Div(subtitle, style={
                "color": MUTED,
                "fontSize": "11px",
                "marginTop": "7px"
            })
        )

    return html.Div(children, style={
        "background": PANEL,
        "padding": "18px",
        "borderRadius": "10px",
        "minHeight": "88px"
    })


def empty_figure(title):
    fig = go.Figure()

    fig.update_layout(
        title=title,
        paper_bgcolor=PANEL,
        plot_bgcolor=PANEL,
        font={"color": WHITE},
        margin={"l": 45, "r": 20, "t": 55, "b": 45},
        height=340,
        xaxis={"gridcolor": GRID},
        yaxis={"gridcolor": GRID}
    )

    return fig


def make_graph(title, x, series, ylabel, x_title="Simulation time (s)"):
    fig = go.Figure()

    for name, values, color in series:
        fig.add_trace(go.Scatter(
            x=x,
            y=values,
            name=name,
            mode="lines",
            line={"width": 2, "color": color}
        ))

    fig.update_layout(
        title=title,
        paper_bgcolor=PANEL,
        plot_bgcolor=PANEL,
        font={"color": WHITE},
        xaxis={"title": x_title, "gridcolor": GRID},
        yaxis={"title": ylabel, "gridcolor": GRID},
        margin={"l": 50, "r": 20, "t": 55, "b": 50},
        height=340,
        legend={"orientation": "h", "y": 1.12}
    )

    return fig


def make_experiment_table(df):
    if df.empty:
        return html.Div(
            "No completed experimental trials recorded yet.",
            style={"color": MUTED, "padding": "16px"}
        )

    columns = [
        ("Trial", "Trial"),
        ("Detection_Latency", "Detection latency (s)"),
        ("Recovery_Duration", "Recovery duration (s)"),
        ("Total_Response_Time", "Total response (s)"),
        ("Final_Speed", "Final speed (km/h)"),
        ("Result", "Result")
    ]

    header = html.Tr([
        html.Th(label, style={
            "textAlign": "left",
            "padding": "11px",
            "color": CYAN,
            "borderBottom": f"1px solid {GRID}",
            "whiteSpace": "nowrap"
        })
        for _, label in columns
    ])

    rows = []

    for _, row in df.iloc[::-1].iterrows():
        cells = []

        for key, _ in columns:
            value = row.get(key)

            if pd.isna(value):
                text = "—"
            elif key == "Trial":
                text = str(int(value))
            elif key == "Result":
                text = str(value)
            else:
                text = f"{float(value):.3f}"

            cells.append(html.Td(text, style={
                "padding": "10px",
                "borderBottom": f"1px solid {GRID}",
                "color": GREEN if key == "Result" and str(value).upper() == "SUCCESS" else WHITE,
                "whiteSpace": "nowrap"
            }))

        rows.append(html.Tr(cells))

    return html.Div(
        html.Table(
            [html.Thead(header), html.Tbody(rows)],
            style={
                "width": "100%",
                "borderCollapse": "collapse",
                "fontSize": "13px"
            }
        ),
        style={
            "overflowX": "auto",
            "background": PANEL,
            "borderRadius": "10px",
            "padding": "8px 14px"
        }
    )


app.layout = html.Div([

    html.H1("COGNITIVE RECOVERY FRAMEWORK", style={
        "color": WHITE,
        "fontSize": "30px"
    }),

    html.Div(
        "AUTONOMOUS VEHICLE INTELLIGENCE | WEBOTS BMW X5",
        style={"color": CYAN, "letterSpacing": "2px"}
    ),

    html.Hr(style={"borderColor": GRID}),

    html.H2(id="status", style={"color": WHITE}),

    html.Div(id="metrics", style={
        "display": "grid",
        "gridTemplateColumns": "repeat(auto-fit,minmax(180px,1fr))",
        "gap": "12px"
    }),

    html.Div([
        dcc.Graph(id="steering"),
        dcc.Graph(id="speed"),
        dcc.Graph(id="gyro")
    ], style={
        "display": "grid",
        "gridTemplateColumns": "repeat(3,minmax(0,1fr))",
        "gap": "12px"
    }),

    html.H3("VEHICLE-DYNAMICS YAW MONITOR — SHADOW MODE", style={
        "color": CYAN,
        "marginTop": "22px"
    }),

    html.Div(
        "Expected yaw is calculated from requested steering, GPS speed and the BMW X5 wheelbase. "
        "This monitor is observational only; it does not trigger fault detection or recovery.",
        style={"color": MUTED, "fontSize": "12px", "marginBottom": "8px"}
    ),

    html.Div([
        dcc.Graph(id="yaw-model"),
        dcc.Graph(id="yaw-residual")
    ], style={
        "display": "grid",
        "gridTemplateColumns": "repeat(2,minmax(0,1fr))",
        "gap": "12px"
    }),

    html.Div([
        dcc.Graph(id="error"),

        html.Div([
            html.H3("COGNITIVE DECISION ENGINE", style={"color": CYAN}),
            html.Div(id="diagnosis", style={"color": WHITE, "fontSize": "16px"}),

            html.Hr(style={"borderColor": GRID}),

            html.H3("RECOVERY & SAFETY", style={"color": CYAN}),
            html.Div(id="recovery", style={"color": WHITE, "fontSize": "16px"}),

            html.Hr(style={"borderColor": GRID}),

            html.H3("LATEST EVENT", style={"color": CYAN}),
            html.Div(id="event", style={"color": WHITE}),

            html.Hr(style={"borderColor": GRID}),

            html.H3("FAULT & RECOVERY EVENT HISTORY", style={"color": CYAN}),
            html.Div(id="event-log", style={"color": WHITE})

        ], style={
            "background": PANEL,
            "padding": "20px",
            "borderRadius": "10px"
        })

    ], style={
        "display": "grid",
        "gridTemplateColumns": "repeat(2,minmax(0,1fr))",
        "gap": "12px"
    }),

    html.H2("EXPERIMENTAL VALIDATION", style={
        "color": CYAN,
        "marginTop": "28px"
    }),

    html.Div(id="experiment-metrics", style={
        "display": "grid",
        "gridTemplateColumns": "repeat(5,minmax(0,1fr))",
        "gap": "12px"
    }),

    dcc.Graph(id="trial-performance"),

    html.H3("COMPLETED EXPERIMENT RECORDS", style={"color": CYAN}),

    html.Div(id="experiment-table"),

    html.Div(id="experiment-note", style={
        "color": MUTED,
        "fontSize": "12px",
        "marginTop": "10px"
    }),

    html.H2("PHASE II — FAULT-INJECTION TRIAL OUTCOME AUDIT", style={
        "color": CYAN,
        "marginTop": "30px"
    }),

    html.Div(
        "One row is recorded for every fault-injection attempt. SUCCESS requires verified safe state; "
        "other outcomes distinguish missed detection, operator interruption, recovery timeout and simulation interruption.",
        style={"color": MUTED, "fontSize": "12px", "marginBottom": "10px"}
    ),

    html.Div(id="outcome-metrics", style={
        "display": "grid",
        "gridTemplateColumns": "repeat(auto-fit,minmax(155px,1fr))",
        "gap": "12px"
    }),

    html.Div(id="outcome-table"),

    html.Div(id="outcome-note", style={
        "color": MUTED,
        "fontSize": "12px",
        "marginTop": "10px"
    }),

    html.H3("LIVE EXPERIMENT TELEMETRY", style={
        "color": CYAN,
        "marginTop": "28px"
    }),

    html.Div(id="summary", style={"color": WHITE}),

    html.Div(id="health", style={
        "color": MUTED,
        "marginTop": "12px",
        "fontSize": "11px"
    }),

    dcc.Interval(id="timer", interval=1000, n_intervals=0)

], style={
    "background": BG,
    "minHeight": "100vh",
    "padding": "25px",
    "fontFamily": "Arial",
    "color": WHITE
})


@app.callback(
    Output("status", "children"),
    Output("metrics", "children"),
    Output("steering", "figure"),
    Output("speed", "figure"),
    Output("gyro", "figure"),
    Output("yaw-model", "figure"),
    Output("yaw-residual", "figure"),
    Output("error", "figure"),
    Output("diagnosis", "children"),
    Output("recovery", "children"),
    Output("event", "children"),
    Output("event-log", "children"),
    Output("summary", "children"),
    Output("health", "children"),
    Output("experiment-metrics", "children"),
    Output("trial-performance", "figure"),
    Output("experiment-table", "children"),
    Output("experiment-note", "children"),
    Output("outcome-metrics", "children"),
    Output("outcome-table", "children"),
    Output("outcome-note", "children"),
    Input("timer", "n_intervals")
)


def update(_):

    df = load_telemetry()
    experiments = load_experiments()
    outcomes = load_trial_outcomes()

    # LIVE VEHICLE TELEMETRY

    if df.empty:

        status = "WAITING FOR WEBOTS TELEMETRY"

        metrics = [
            card("VEHICLE SPEED", "—"),
            card("REQUESTED STEERING", "—"),
            card("APPLIED STEERING", "—"),
            card("STEERING ERROR", "—"),
            card("GYRO Z ANGULAR RATE", "—", WHITE,
                 "Angular velocity (rad/s)")
        ]

        steering_fig = empty_figure("STEERING COMMAND RESPONSE")
        speed_fig = empty_figure("VEHICLE SPEED PROFILE")
        gyro_fig = empty_figure("GYROSCOPE ANGULAR VELOCITY (X / Y / Z)")
        yaw_model_fig = empty_figure("EXPECTED VS MEASURED YAW RATE")
        yaw_residual_fig = empty_figure("YAW MODEL RESIDUAL (SHADOW MONITOR)")
        error_fig = empty_figure("FAULT DETECTION SIGNAL")

        diagnosis = "Waiting for fault data"
        recovery = "Waiting for recovery data"
        latest_event = "No telemetry received"

        event_items = [
            html.Div("No events recorded.", style={"color": MUTED})
        ]

        telemetry_summary = "0 telemetry samples"
        health = f"Waiting for {TELEMETRY_CSV}"

        status_display = html.Span(status, style={"color": MUTED})

    else:

        r = df.iloc[-1]

        fault = bool(r.fault_detected)
        active = bool(r.recovery_active)
        safe = bool(r.safe_state)

        status = (
            "SAFE STATE VERIFIED" if safe else
            "RECOVERY IN PROGRESS" if active else
            "FAULT DETECTED" if fault else
            "NORMAL OPERATION"
        )

        status_color = GREEN if safe else RED if fault or active else WHITE

        status_display = html.Span(
            status,
            style={"color": status_color}
        )

        metrics = [
            card("VEHICLE SPEED", f"{r.speed:.2f} km/h"),
            card("REQUESTED STEERING", f"{r.requested_steering:.3f}"),
            card("APPLIED STEERING", f"{r.applied_steering:.3f}"),
            card(
                "STEERING ERROR",
                f"{r.steering_error:.3f}",
                RED if r.steering_error > 0.05 else GREEN
            ),
            card(
                "GYRO Z ANGULAR RATE",
                f"{r.gyro_z:.3f} rad/s" if pd.notna(r.gyro_z) else "N/A",
                CYAN,
                "Vertical-axis angular rate"
            ),
            card(
                "YAW MODEL RESIDUAL",
                f"{r.yaw_residual:+.3f} rad/s" if pd.notna(r.yaw_residual) else "N/A",
                AMBER,
                "Measured minus expected (shadow mode)"
            )
        ]

        steering_fig = make_graph(
            "STEERING COMMAND RESPONSE",
            df.time,
            [
                ("Requested", df.requested_steering, CYAN),
                ("Applied", df.applied_steering, GREEN)
            ],
            "Steering command (rad)"
        )

        speed_fig = make_graph(
            "VEHICLE SPEED PROFILE",
            df.time,
            [("Vehicle speed", df.speed, GREEN)],
            "Speed (km/h)"
        )

        gyro_fig = make_graph(
            "GYROSCOPE ANGULAR VELOCITY (X / Y / Z)",
            df.time,
            [
                ("Gyro X", df.gyro_x, CYAN),
                ("Gyro Y", df.gyro_y, AMBER),
                ("Gyro Z", df.gyro_z, GREEN)
            ],
            "Angular velocity (rad/s)"
        )
        gyro_fig.add_hline(
            y=0,
            line_dash="dot",
            line_color=MUTED
        )

        yaw_model_fig = make_graph(
            "EXPECTED VS MEASURED YAW RATE",
            df.time,
            [
                ("Expected (bicycle model)", df.expected_yaw_rate, CYAN),
                ("Measured (Gyro Z)", df.gyro_z, GREEN)
            ],
            "Yaw rate (rad/s)"
        )
        yaw_residual_fig = make_graph(
            "YAW MODEL RESIDUAL (SHADOW MONITOR)",
            df.time,
            [("Measured - Expected", df.yaw_residual, AMBER)],
            "Yaw residual (rad/s)"
        )
        yaw_residual_fig.add_hline(
            y=0,
            line_dash="dot",
            line_color=MUTED
        )

        error_fig = make_graph(
            "FAULT DETECTION SIGNAL",
            df.time,
            [("Steering discrepancy", df.steering_error, RED)],
            "Absolute discrepancy"
        )

        error_fig.add_hline(
            y=0.05,
            line_dash="dash",
            line_color=AMBER,
            annotation_text="Detection threshold: 0.05"
        )

        diagnosis = (
            "Reduced steering response detected"
            if fault else "No fault currently confirmed"
        )

        recovery = (
            "Safe stop verified" if safe else
            "Controlled safe stop active" if active else
            "Recovery not active"
        )

        latest_event = str(r.event)

        history = df[
            df["event"].astype(str) != "NORMAL"
        ].copy()

        history = history[
            history["event"] != history["event"].shift(1)
        ]

        history = history.tail(15).iloc[::-1]

        event_items = [
            html.Div(
                f'{row["time"]:.2f}s | {row["event"]}',
                style={
                    "padding": "9px",
                    "borderBottom": f"1px solid {GRID}",
                    "color": RED if "FAULT" in str(row["event"]) else GREEN
                }
            )
            for _, row in history.iterrows()
        ]

        if not event_items:
            event_items = [
                html.Div("No fault or recovery events recorded.",
                         style={"color": MUTED})
            ]

        latest_gyro_z = (
            f"{r.gyro_z:.3f} rad/s" if pd.notna(r.gyro_z) else "unavailable"
        )
        telemetry_summary = (
            f"Telemetry samples: {len(df)} | "
            f"Fault samples: {int(df.fault_detected.sum())} | "
            f"Recovery samples: {int(df.recovery_active.sum())} | "
            f"Safe-state samples: {int(df.safe_state.sum())} | "
            f"Latest Gyro Z: {latest_gyro_z}"
        )

        health = (
            f"Telemetry: {TELEMETRY_CSV} | "
            f"Last refreshed: {datetime.now():%H:%M:%S}"
        )

    # EXPERIMENTAL VALIDATION

    if experiments.empty:

        experiment_metrics = [
            card("RECORDED TRIALS", "0"),
            card("SUCCESSFUL RECORDS", "0", GREEN),
            card("MEAN DETECTION LATENCY", "—", WHITE),
            card("MEAN RECOVERY DURATION", "—", WHITE),
            card("MEAN TOTAL RESPONSE", "—", WHITE)
        ]

        trial_fig = empty_figure(
            "TRIAL-BY-TRIAL RECOVERY PERFORMANCE"
        )

        experiment_table = make_experiment_table(experiments)

        experiment_note = (
            f"No experiment records found at {EXPERIMENT_CSV}"
        )

    else:

        detection_mean = experiments["Detection_Latency"].mean()
        recovery_mean = experiments["Recovery_Duration"].mean()
        response_mean = experiments["Total_Response_Time"].mean()

        n_trials = len(experiments)

        successes = int(
            (experiments["Result"] == "SUCCESS").sum()
        )

        experiment_metrics = [
            card("RECORDED TRIALS", str(n_trials), CYAN),
            card("SUCCESSFUL RECORDS", str(successes), GREEN),

            card(
                "MEAN DETECTION LATENCY",
                f"{detection_mean:.3f} s"
                if pd.notna(detection_mean) else "—",
                WHITE
            ),

            card(
                "MEAN RECOVERY DURATION",
                f"{recovery_mean:.3f} s"
                if pd.notna(recovery_mean) else "—",
                WHITE
            ),

            card(
                "MEAN TOTAL RESPONSE",
                f"{response_mean:.3f} s"
                if pd.notna(response_mean) else "—",
                WHITE
            )
        ]

        trial_fig = go.Figure()

        trial_fig.add_trace(go.Scatter(
            x=experiments["Trial"],
            y=experiments["Detection_Latency"],
            mode="lines+markers",
            name="Detection latency",
            line={"color": CYAN, "width": 2}
        ))

        trial_fig.add_trace(go.Scatter(
            x=experiments["Trial"],
            y=experiments["Recovery_Duration"],
            mode="lines+markers",
            name="Recovery duration",
            line={"color": GREEN, "width": 2}
        ))

        trial_fig.add_trace(go.Scatter(
            x=experiments["Trial"],
            y=experiments["Total_Response_Time"],
            mode="lines+markers",
            name="Total response time",
            line={"color": AMBER, "width": 2}
        ))

        trial_fig.update_layout(
            title="TRIAL-BY-TRIAL RECOVERY PERFORMANCE",
            paper_bgcolor=PANEL,
            plot_bgcolor=PANEL,
            font={"color": WHITE},
            xaxis={
                "title": "Trial number",
                "gridcolor": GRID,
                "dtick": 1
            },
            yaxis={
                "title": "Time (seconds)",
                "gridcolor": GRID
            },
            margin={"l": 50, "r": 20, "t": 55, "b": 50},
            height=380,
            legend={"orientation": "h", "y": 1.12}
        )

        experiment_table = make_experiment_table(experiments)

        experiment_note = (
            f"Legacy success-only records: {successes} of {n_trials}. "
            "This table retains the historical experiment_results.csv format. "
            "For Phase II, consult the all-attempt outcome audit below, "
            "which separately records successful, missed, interrupted and timed-out attempts."
        )

    # PHASE II: ALL-ATTEMPT OUTCOME AUDIT
    if outcomes.empty:
        outcome_metrics = [
            card("FAULT-INJECTION ATTEMPTS", "0"),
            card("SUCCESSFUL RECOVERIES", "0", GREEN),
            card("FAULT NOT DETECTED", "0", AMBER),
            card("OPERATOR INTERRUPTED", "0", RED),
            card("RECOVERY TIMEOUTS", "0", RED),
            card("SIMULATION INTERRUPTED", "0", RED)
        ]
        outcome_table = make_trial_outcome_table(outcomes)
        outcome_note = (
            f"No Phase II outcome records found at {TRIAL_OUTCOME_CSV}. "
            "The first new attempt will create this file automatically."
        )
    else:
        result_counts = outcomes["Result"].value_counts()
        total_attempts = len(outcomes)
        successful = int(result_counts.get("SUCCESS", 0))
        not_detected = int(result_counts.get("FAULT_NOT_DETECTED", 0))
        operator_interrupted = int(result_counts.get("OPERATOR_INTERRUPTED", 0))
        recovery_timeouts = int(result_counts.get("RECOVERY_TIMEOUT", 0))
        simulation_interrupted = int(result_counts.get("SIMULATION_INTERRUPTED", 0))

        outcome_metrics = [
            card("FAULT-INJECTION ATTEMPTS", str(total_attempts), CYAN),
            card("SUCCESSFUL RECOVERIES", str(successful), GREEN),
            card("FAULT NOT DETECTED", str(not_detected), AMBER),
            card("OPERATOR INTERRUPTED", str(operator_interrupted), RED),
            card("RECOVERY TIMEOUTS", str(recovery_timeouts), RED),
            card("SIMULATION INTERRUPTED", str(simulation_interrupted), RED)
        ]
        outcome_table = make_trial_outcome_table(outcomes)
        outcome_note = (
            f"Outcome ledger: {TRIAL_OUTCOME_CSV} | "
            f"Successful recovery records: {successful}/{total_attempts}. "
            "Only SUCCESS means the safe-state condition was verified. "
            "RECOVERY_TIMEOUT is a failed recovery deadline; the controller's existing braking logic remains active."
        )

    return (
        status_display,
        metrics,
        steering_fig,
        speed_fig,
        gyro_fig,
        yaw_model_fig,
        yaw_residual_fig,
        error_fig,
        diagnosis,
        recovery,
        latest_event,
        event_items,
        telemetry_summary,
        health,
        experiment_metrics,
        trial_fig,
        experiment_table,
        experiment_note,
        outcome_metrics,
        outcome_table,
        outcome_note
    )


if __name__ == "__main__":
    app.run(debug=False, host="127.0.0.1", port=8050)
