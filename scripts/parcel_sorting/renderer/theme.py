"""Industrial HMI theme for the renderer.

Dark control-panel palette — charcoal ground, amber accents, color-coded
status LEDs — the look of a machine console (发那科/倍福-style HMI) rather
than a desktop app.  All colors live here so the panels stay declarative.

Palette contract:
  BG            window / frame ground
  PANEL_BG      LabelFrame body, notebook tab background
  INPUT_BG      combobox / spinbox / scale trough / selected tab
  BUTTON_BG     buttons, scrollbar
  HEADER_BG     title bar and footer strip
  ACCENT        amber — section titles, primary actions, selected tab
  LED_*         status colors: ok green / fault red / warn amber /
                info blue / idle gray (never rely on color alone — every
                LED is always paired with text)
"""

from __future__ import annotations

import tkinter as tk
from tkinter import font as tkfont
from tkinter import ttk

# ---- palette ----
BG = "#1e2225"
PANEL_BG = "#262b2f"
INPUT_BG = "#2e3438"
BUTTON_BG = "#31383e"
HEADER_BG = "#16191c"
CONSOLE_BG = "#121518"   # error-analysis text console

TEXT = "#d7dde2"
TEXT_DIM = "#8b959d"
ACCENT = "#ffb300"
BORDER = "#3d454c"

LED_OK = "#00c853"
LED_FAULT = "#ff5252"
LED_WARN = "#ffab00"
LED_INFO = "#4fc3f7"
LED_IDLE = "#6b737b"

UI_FONT = "TkDefaultFont"   # overwritten by apply_theme()

_CJK_CANDIDATES = (
    "Noto Sans CJK SC", "Noto Sans SC", "Source Han Sans SC",
    "WenQuanYi Micro Hei", "WenQuanYi Zen Hei", "AR PL UMing CN", "SimHei",
)


def _pick_family(families: set[str], candidates, fallback: str) -> str:
    for name in candidates:
        if name in families:
            return name
    return fallback


def apply_theme(root: tk.Tk) -> str:
    """Configure named fonts + ttk styles.  Returns the chosen UI font family."""
    families = set(tkfont.families(root))
    ui = _pick_family(families, _CJK_CANDIDATES,
                      tkfont.nametofont("TkDefaultFont").actual("family"))
    global UI_FONT
    UI_FONT = ui

    tkfont.nametofont("TkDefaultFont").configure(family=ui, size=10)
    tkfont.nametofont("TkTextFont").configure(family=ui, size=10)
    tkfont.nametofont("TkFixedFont").configure(family="DejaVu Sans Mono", size=10)

    style = ttk.Style(root)
    style.theme_use("clam")
    root.configure(bg=BG)

    style.configure(".", background=BG, foreground=TEXT,
                    fieldbackground=INPUT_BG, bordercolor=BORDER,
                    lightcolor=BG, darkcolor=BG, troughcolor=INPUT_BG)
    style.configure("TFrame", background=BG)
    style.configure("TLabel", background=BG, foreground=TEXT)
    style.configure("Dim.TLabel", foreground=TEXT_DIM)
    style.configure("Title.TLabel", foreground=ACCENT,
                    font=(ui, 12, "bold"))

    style.configure("TLabelframe", background=BG, bordercolor=BORDER,
                    borderwidth=1)
    style.configure("TLabelframe.Label", background=BG, foreground=ACCENT,
                    font=(ui, 9, "bold"))

    style.configure("TButton", background=BUTTON_BG, foreground=TEXT,
                    bordercolor=BORDER, focuscolor=BUTTON_BG,
                    padding=(8, 3))
    style.map("TButton",
              background=[("pressed", "#22272b"), ("active", "#3a4248")],
              foreground=[("disabled", "#5a636b")])
    style.configure("Accent.TButton", background="#4d3d00",
                    foreground=ACCENT)
    style.map("Accent.TButton",
              background=[("pressed", "#33290a"), ("active", "#5c4805")])

    style.configure("TCheckbutton", background=BG, foreground=TEXT)
    style.map("TCheckbutton", background=[("active", BG)],
              indicatorcolor=[("selected", ACCENT)])

    style.configure("TCombobox", fieldbackground=INPUT_BG, background=INPUT_BG,
                    foreground=TEXT, arrowcolor=TEXT)
    style.map("TCombobox", fieldbackground=[("readonly", INPUT_BG)],
              foreground=[("readonly", TEXT)])

    style.configure("TSpinbox", fieldbackground=INPUT_BG, foreground=TEXT,
                    background=BUTTON_BG, arrowcolor=TEXT)

    style.configure("TNotebook", background=BG, borderwidth=0)
    style.configure("TNotebook.Tab", background=PANEL_BG, foreground=TEXT_DIM,
                    padding=(16, 6), bordercolor=BORDER)
    style.map("TNotebook.Tab",
              background=[("selected", INPUT_BG)],
              foreground=[("selected", ACCENT)])

    style.configure("Vertical.TScrollbar", background=BUTTON_BG,
                    troughcolor=BG, arrowcolor=TEXT)
    style.configure("Horizontal.TScrollbar", background=BUTTON_BG,
                    troughcolor=BG, arrowcolor=TEXT)
    return ui


def led(parent, color: str = LED_IDLE, size: int = 11) -> tk.Label:
    """Status LED — a colored dot label.  Always pair it with text."""
    return tk.Label(parent, text="●", bg=BG, fg=color,
                    font=("DejaVu Sans", size))


def set_led(widget: tk.Label, color: str) -> None:
    widget.configure(fg=color)


def style_scale(scale: tk.Scale) -> None:
    """Dark-flat look for the 13-DOF arm sliders."""
    scale.configure(bg=BG, fg=TEXT, troughcolor=INPUT_BG, bd=0,
                    highlightthickness=0, activebackground=ACCENT,
                    sliderrelief=tk.FLAT, sliderlength=18, width=12)
