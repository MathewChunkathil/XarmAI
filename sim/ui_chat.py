"""Chat view of the Talk panel (Dear PyGui): you / robot messages + inline cards.  SIMULATION ONLY.

    chat = Chat(app, dpg)                       # app: sim_app.App (pal, U, L, th, roles, callbacks on_card_*)
    chat.msg("you", "put red in zone 1");  chat.msg("robot", "Done.", "green")
    card = chat.confirm_card("Did you mean:", ["place red in zone 1", ...])     # tick boxes + Yes / No
    card = chat.fail_card("Step 2 failed", "why ...", can_reset=True)           # Retry / Skip / Reset cube
    rc = chat.run_card(); chat.update_run(rc, rows)                             # live task list of a running command

Everything is drawn from the main thread only (callbacks just put requests into app queues). The chat scrolls inside its own
child window; new items scroll into view. Colours follow the palette roles (high contrast aware).
"""
from sim import ui_build

MAX_ITEMS = 80
ST_MARK = {"queued": ("o", "muted"), "running": (">", "accent"), "done": ("OK", "green"), "failed": ("X", "red"),
           "skipped": ("-", "amber"), "stopped": ("-", "amber")}
ST_WORD = {"queued": "waiting", "running": "running", "done": "done", "failed": "failed", "skipped": "skipped", "stopped": "stopped"}


def make_themes(dpg, pal, sc):
    """chat background + card styles (rebuilt when the palette changes)."""
    out = {}

    def child(bg, border, rounding=8):
        with dpg.theme() as th:
            with dpg.theme_component(dpg.mvChildWindow):
                dpg.add_theme_color(dpg.mvThemeCol_ChildBg, bg, category=dpg.mvThemeCat_Core)
                dpg.add_theme_color(dpg.mvThemeCol_Border, border, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_ChildRounding, sc(rounding), category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_ChildBorderSize, 1.5, category=dpg.mvThemeCat_Core)
                dpg.add_theme_style(dpg.mvStyleVar_WindowPadding, sc(10), sc(8), category=dpg.mvThemeCat_Core)
        return th
    out["chat"] = child(pal["map_bg"], pal["border"], 8)
    out["card"] = child(pal["panel2"], pal["amber"], 8)
    out["card_fail"] = child(pal["panel2"], pal["red"], 8)
    out["card_run"] = child(pal["panel2"], pal["border"], 8)
    return out


class Chat:
    TAG = "chat_win"

    def __init__(self, app, dpg):
        self.app, self.dpg = app, dpg
        self.items = []                    # top-level item ids in order (messages + cards)
        self.scroll = 0

    # ------------------------------------------------------------------ plumbing
    def _txt(self, parent, label, role, **kw):
        kw.setdefault("wrap", 0)
        return ui_build.text(self.app, self.dpg, label, role, parent=parent, **kw)

    def _add(self, item):
        self.items.append(item)
        self.scroll = 10
        while len(self.items) > MAX_ITEMS:
            self.drop(self.items[0])

    def drop(self, item):
        """Delete a message / card and forget its palette roles."""
        dpg = self.dpg
        if item in self.items:
            self.items.remove(item)
        if dpg.does_item_exist(item):
            kids = set()

            def walk(i):
                for slot in (0, 1, 2, 3):
                    for k in dpg.get_item_children(i, slot) or []:
                        if k not in kids:
                            kids.add(k)
                            walk(k)
            walk(item)
            kids.add(item)
            self.app.roles[:] = [(i, r) for i, r in self.app.roles if i not in kids]
            dpg.delete_item(item)

    def tick(self):
        """Scroll to the newest item once the layout has caught up (a few frames after something was added)."""
        if self.scroll > 0 and self.dpg.does_item_exist(self.TAG):
            self.scroll -= 1
            self.dpg.set_y_scroll(self.TAG, 1e6)

    def clear(self):
        for i in list(self.items):
            self.drop(i)

    # ------------------------------------------------------------------ plain messages
    def msg(self, who, text, role=None):
        if not text:
            return None
        if who == "you":
            label, role = "You: " + text, role or "accent"
        else:
            label, role = text, role or "text"
        item = self._txt(self.TAG, label, role)
        self._add(item)
        return item

    # ------------------------------------------------------------------ cards
    def _card(self, theme):
        dpg = self.dpg
        c = dpg.add_child_window(parent=self.TAG, width=-1, auto_resize_y=True, border=True, no_scrollbar=True)
        dpg.bind_item_theme(c, self.app.chat_th[theme])
        self._add(c)
        return c

    def _btn_w(self, n):
        U = self.app.U
        L = self.app.L
        inner = (L["left"].w if L else 330) - 62 * U
        return max(40, int((inner - (n - 1) * 8 * U) / n))

    def _button(self, parent, label, cb, user, w, theme, tag=None):
        dpg = self.dpg
        b = dpg.add_button(label=label, callback=cb, user_data=user, width=w, height=int(30 * self.app.U), parent=parent, **({"tag": tag} if tag else {}))
        if theme is not None:
            dpg.bind_item_theme(b, theme)
        return b

    def confirm_card(self, question, rows, hint="Untick a step to leave it out."):
        """Plan card: question, one tick box per step (ticked = do it), notes, [Yes] [No]. -> dict of item ids."""
        dpg, app = self.dpg, self.app
        card = self._card("card")
        d = {"card": card, "ticks": [], "kind": "confirm"}
        d["q"] = self._txt(card, question, "amber")
        for i, r in enumerate(rows):
            with dpg.group(horizontal=True, parent=card) as g:
                tk = dpg.add_checkbox(default_value=True, callback=app.on_card_tick, user_data=i)
                self._txt(g, "%d) %s" % (i + 1, r), "text")
            d["ticks"].append(tk)
        d["note"] = self._txt(card, hint if len(rows) > 1 else "", "muted")
        d["warn"] = self._txt(card, "Checking the motion ...", "muted")
        with dpg.group(horizontal=True, parent=card) as bar:
            w = self._btn_w(2)
            d["yes"] = self._button(bar, "Yes, do it  (Y)", app.on_card_btn, "yes", w, app.th["primary"])
            d["no"] = self._button(bar, "No  (N)", app.on_card_btn, "no", w, None)
        return d

    def set_card_note(self, d, text, role="muted"):
        dpg = self.dpg
        if d and dpg.does_item_exist(d["warn"]):
            dpg.set_value(d["warn"], text)
            dpg.configure_item(d["warn"], color=self.app.pal[role], show=bool(text))
            self.app.roles[:] = [(i, r) for i, r in self.app.roles if i != d["warn"]] + [(d["warn"], role)]
            self.scroll = 10

    def fail_card(self, headline, body, can_reset=True):
        """Failure card: headline (red), plain explanation, [Retry] [Skip] [Reset cube]."""
        dpg, app = self.dpg, self.app
        card = self._card("card_fail")
        d = {"card": card, "kind": "fail"}
        self._txt(card, headline, "red")
        if body:
            self._txt(card, body, "soft")
        with dpg.group(horizontal=True, parent=card) as bar:
            n = 3 if can_reset else 2
            w = self._btn_w(n)
            self._button(bar, "Retry  (Y)", app.on_card_btn, "retry", w, app.th["primary"])
            self._button(bar, "Skip  (N)", app.on_card_btn, "skip", w, None)
            if can_reset:
                self._button(bar, "Reset cube", app.on_card_btn, "resetcube", w, None)
        return d

    def refuse_card(self, headline, reasons, note="Nothing was moved."):
        """Refusal card (safety box): red headline, one plain-language reason per refused step, no Yes button."""
        card = self._card("card_fail")
        d = {"card": card, "kind": "refuse"}
        self._txt(card, headline, "red")
        for r in reasons:
            self._txt(card, r, "soft")
        if note:
            self._txt(card, note, "muted")
        with self.dpg.group(horizontal=True, parent=card) as bar:           # a way out, not only words
            self._button(bar, "Reset all cubes  (R)", self.app.on_card_btn, "resetall", self._btn_w(2), self.app.th["primary"])
        return d

    def run_card(self):
        card = self._card("card_run")
        return {"card": card, "kind": "run", "rows": []}

    def update_run(self, d, rows, title=None):
        """rows = [[text, state, err], ...] (the app's task_rows). Rebuilds the small list (cheap)."""
        dpg = self.dpg
        if not d or not dpg.does_item_exist(d["card"]):
            return
        card = d["card"]
        dead = set(dpg.get_item_children(card, 1) or [])
        self.app.roles[:] = [(i, r) for i, r in self.app.roles if i not in dead]
        dpg.delete_item(card, children_only=True)
        if title:
            self._txt(card, title, "accent")
        for i, (txt, st, err) in enumerate(rows, 1):
            mark, role = ST_MARK.get(st, ("?", "muted"))
            line = "%s  %d) %s" % (mark, i, txt) + (("  (%s mm)" % err) if err not in ("", "-", None) and st == "done" else "")
            self._txt(card, line, role)
        self.scroll = 10
