// Nurbix web site: finds the visitor's system, points the download buttons at its files and
// lists every file of the latest release from latest.json (written at each release). No
// cookies, no tracking, no requests to other sites.
(function () {
  "use strict";
  var lang = document.body.getAttribute("data-lang") || "en";
  var T = {
    en: { windows: "Windows", macos: "macOS", linux: "Linux", installer: "Installer",
          zip: "Portable zip", app: "App (Apple Silicon and Intel)", appimage: "AppImage",
          tar: "Archive (.tar.gz)", other: "File", download_for: "Download for ",
          version: "Version ", released: "released ", sha: "SHA-256: ",
          pending: "The first release is being prepared. Come back soon.",
          failed: "The list of files could not be loaded. Try again later." },
    tr: { windows: "Windows", macos: "macOS", linux: "Linux", installer: "Kurulum programı",
          zip: "Taşınabilir zip", app: "Uygulama (Apple Silicon ve Intel)", appimage: "AppImage",
          tar: "Arşiv (.tar.gz)", other: "Dosya", download_for: "İndir: ",
          version: "Sürüm ", released: "yayın tarihi ", sha: "SHA-256: ",
          pending: "İlk sürüm hazırlanıyor. Yakında burada.",
          failed: "Dosya listesi yüklenemedi. Biraz sonra yeniden deneyin." }
  }[lang] || {};

  var root = document.documentElement;

  // ----- the look: theme, header, menu, tabs, reveal, tilt, table of contents -----
  var themeBtn = document.querySelector("[data-theme-toggle]");
  if (themeBtn) themeBtn.addEventListener("click", function () {
    var now = root.getAttribute("data-theme") ||
      (window.matchMedia && matchMedia("(prefers-color-scheme: light)").matches ? "light" : "dark");
    var next = now === "light" ? "dark" : "light";
    root.setAttribute("data-theme", next);
    try { localStorage.setItem("nurbix-theme", next); } catch (e) { /* private window */ }
  });

  var top = document.querySelector(".top");
  function onScroll() { if (top) top.classList.toggle("scrolled", window.scrollY > 8); }
  window.addEventListener("scroll", onScroll, { passive: true });
  onScroll();

  var menu = document.querySelector(".menu-btn");
  if (menu && top) {
    menu.addEventListener("click", function () {
      var open = top.classList.toggle("open");
      menu.setAttribute("aria-expanded", open ? "true" : "false");
    });
    document.querySelectorAll(".nav a").forEach(function (a) {
      a.addEventListener("click", function () { top.classList.remove("open"); menu.setAttribute("aria-expanded", "false"); });
    });
  }

  var page = document.body.getAttribute("data-page");
  document.querySelectorAll("[data-nav]").forEach(function (a) {
    if (a.getAttribute("data-nav") === page) { a.classList.add("here"); a.setAttribute("aria-current", "page"); }
  });

  // tabs: arrow keys move between them, one panel shows
  document.querySelectorAll("[data-tabs]").forEach(function (box) {
    var tabs = Array.prototype.slice.call(box.querySelectorAll('[role="tab"]'));
    function show(tab, focus) {
      tabs.forEach(function (t) {
        var on = t === tab;
        t.setAttribute("aria-selected", on ? "true" : "false");
        t.tabIndex = on ? 0 : -1;
        var p = document.getElementById(t.getAttribute("aria-controls"));
        if (p) p.classList.toggle("active", on);
      });
      if (focus) tab.focus();
    }
    tabs.forEach(function (t, i) {
      t.addEventListener("click", function () { show(t); });
      t.addEventListener("keydown", function (e) {
        var k = e.key === "ArrowRight" ? 1 : e.key === "ArrowLeft" ? -1 : 0;
        if (k) { e.preventDefault(); show(tabs[(i + k + tabs.length) % tabs.length], true); }
      });
    });
    if (tabs.length) show(tabs[0]);
  });

  // things fade in as they come into view
  var reveals = document.querySelectorAll(".reveal");
  if ("IntersectionObserver" in window) {
    var io = new IntersectionObserver(function (es) {
      es.forEach(function (e) { if (e.isIntersecting) { e.target.classList.add("in"); io.unobserve(e.target); } });
    }, { rootMargin: "0px 0px -8% 0px", threshold: 0.08 });
    reveals.forEach(function (r) { io.observe(r); });
  } else {
    reveals.forEach(function (r) { r.classList.add("in"); });
  }

  // the program's window leans back and straightens as it scrolls into view
  var win = document.querySelector(".showcase .window");
  var still = window.matchMedia && matchMedia("(prefers-reduced-motion: reduce)").matches;
  if (win && !still) {
    var ticking = false;
    var tilt = function () {
      ticking = false;
      if (window.innerWidth <= 900) { win.style.transform = ""; return; }
      var r = win.getBoundingClientRect();
      var t = Math.min(1, Math.max(0, (window.innerHeight - r.top) / (window.innerHeight * 0.9)));
      win.style.transform = "rotateX(" + (14 * (1 - t)).toFixed(2) + "deg) scale(" + (0.96 + 0.04 * t).toFixed(3) + ")";
    };
    window.addEventListener("scroll", function () { if (!ticking) { ticking = true; requestAnimationFrame(tilt); } }, { passive: true });
    window.addEventListener("resize", tilt);
    tilt();
  }

  // a light follows the pointer over the feature tiles
  document.querySelectorAll(".tile").forEach(function (t) {
    t.addEventListener("pointermove", function (e) {
      var r = t.getBoundingClientRect();
      t.style.setProperty("--mx", (e.clientX - r.left) + "px");
      t.style.setProperty("--my", (e.clientY - r.top) + "px");
    });
  });

  // the guide's contents mark the section being read
  var toc = document.querySelector(".toc");
  if (toc && "IntersectionObserver" in window) {
    var links = {};
    toc.querySelectorAll('a[href^="#"]').forEach(function (a) { links[a.getAttribute("href").slice(1)] = a; });
    var heads = Array.prototype.filter.call(document.querySelectorAll(".prose h2[id]"), function (h) { return links[h.id]; });
    var spy = new IntersectionObserver(function (es) {
      es.forEach(function (e) {
        if (!e.isIntersecting) return;
        Object.keys(links).forEach(function (k) { links[k].classList.toggle("here", k === e.target.id); });
      });
    }, { rootMargin: "-80px 0px -70% 0px" });
    heads.forEach(function (h) { spy.observe(h); });
  }

  // ----- downloads -----
  function system() {
    var p = (navigator.userAgentData && navigator.userAgentData.platform) || navigator.platform || "";
    var ua = navigator.userAgent || "";
    if (/win/i.test(p) || /Windows/i.test(ua)) return "windows";
    if (/mac/i.test(p) || /Macintosh|Mac OS X/i.test(ua)) return "macos";
    if (/linux|x11/i.test(p) || /Linux/i.test(ua)) return "linux";
    return null;
  }
  var mine = system();

  function size(n) {
    return n > 1048576 ? (n / 1048576).toFixed(1) + " MB" : Math.round(n / 1024) + " KB";
  }
  function el(tag, cls, text) {
    var e = document.createElement(tag);
    if (cls) e.className = cls;
    if (text != null) e.textContent = text;
    return e;
  }
  // only files on https addresses are linked
  function safe(url) { return /^https:\/\//.test(url || "") ? url : null; }

  // the buttons that say "Download for <system>"
  document.querySelectorAll("[data-os-button]").forEach(function (b) {
    if (mine && T[mine]) {
      b.querySelector("[data-os-name]").textContent = T.download_for + T[mine];
      b.setAttribute("href", "download.html#" + mine);
    }
  });

  var list = document.getElementById("downloads");
  if (!list) return;
  document.querySelectorAll("[data-platform]").forEach(function (c) {
    if (c.getAttribute("data-platform") === mine) c.classList.add("mine");
  });
  fetch("../latest.json", { cache: "no-cache" })
    .then(function (r) { if (r.status === 404) return null; if (!r.ok) throw r; return r.json(); })
    .then(function (rel) {
      var info = document.getElementById("release-info");
      if (!rel || !rel.files || !rel.files.length) {
        info.textContent = T.pending;
        info.className = "release-info pending";
        return;
      }
      info.textContent = T.version + rel.version + (rel.date ? " · " + T.released + rel.date : "");
      rel.files.forEach(function (f) {
        var box = document.querySelector('[data-platform="' + f.platform + '"] .files');
        var url = safe(f.url);
        if (!box || !url) return;
        var li = el("li");
        var main = f.kind === "installer" || f.kind === "app" || f.kind === "appimage";
        var a = el("a", "btn" + (main && f.platform === mine ? " primary" : ""));
        a.href = url;
        a.appendChild(el("span", null, T[f.kind] || T.other));
        if (f.size) a.appendChild(el("small", null, size(f.size)));
        li.appendChild(a);
        if (f.sha256) li.appendChild(el("span", "sum", T.sha + f.sha256));
        box.appendChild(li);
      });
    })
    .catch(function () {
      var info = document.getElementById("release-info");
      info.textContent = T.failed;
      info.className = "release-info pending";
    });
})();
