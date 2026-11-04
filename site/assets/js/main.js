(function () {
  'use strict';

  window.__melfieldReady = true;

  var reduceMotion = window.matchMedia && window.matchMedia('(prefers-reduced-motion: reduce)').matches;

  // ---------- Mobile menu ----------
  var toggle = document.querySelector('.nav-toggle');
  var nav = document.getElementById('site-nav');
  if (toggle && nav) {
    var setOpen = function (open) {
      nav.classList.toggle('is-open', open);
      toggle.setAttribute('aria-expanded', String(open));
      toggle.setAttribute('aria-label', open ? 'Close menu' : 'Open menu');
    };
    toggle.addEventListener('click', function () {
      setOpen(!nav.classList.contains('is-open'));
    });
    nav.addEventListener('click', function (e) {
      if (e.target.closest('a')) setOpen(false);
    });
    document.addEventListener('keydown', function (e) {
      if (e.key === 'Escape' && nav.classList.contains('is-open')) {
        setOpen(false);
        toggle.focus();
      }
    });
    document.addEventListener('click', function (e) {
      if (nav.classList.contains('is-open') && !nav.contains(e.target) && !toggle.contains(e.target)) {
        setOpen(false);
      }
    });
  }

  // ---------- FAQ: smooth open / close ----------
  var DURATION = 320;
  var EASING = 'cubic-bezier(.2, .7, .2, 1)';

  document.querySelectorAll('.faq details').forEach(function (item) {
    var summary = item.querySelector('summary');
    var body = item.querySelector('.faq-body');
    if (!summary || !body || !body.animate) return;
    var running = null;

    summary.addEventListener('click', function (e) {
      if (reduceMotion) return; // native instant toggle
      e.preventDefault();
      // Height at this moment, so a click mid-animation reverses smoothly from where it is
      var currentH = item.open ? body.getBoundingClientRect().height : 0;
      if (running) running.cancel();

      if (!item.open || item.classList.contains('is-closing')) {
        // Open
        item.classList.remove('is-closing');
        var startH = currentH;
        item.open = true;
        var endH = body.scrollHeight;
        running = body.animate(
          [{ height: startH + 'px', opacity: startH ? 1 : 0 }, { height: endH + 'px', opacity: 1 }],
          { duration: DURATION, easing: EASING }
        );
        running.onfinish = function () { running = null; };
      } else {
        // Close
        item.classList.add('is-closing');
        running = body.animate(
          [{ height: currentH + 'px', opacity: 1 }, { height: '0px', opacity: 0 }],
          { duration: DURATION, easing: EASING }
        );
        running.onfinish = function () {
          item.open = false;
          item.classList.remove('is-closing');
          running = null;
        };
      }
    });
  });

  // ---------- Scroll reveal ----------
  var revealEls = document.querySelectorAll('[data-reveal], [data-reveal-group]');

  // Stagger children of groups
  document.querySelectorAll('[data-reveal-group]').forEach(function (group) {
    Array.prototype.forEach.call(group.children, function (child, i) {
      child.style.setProperty('--reveal-delay', Math.min(i * 90, 450) + 'ms');
    });
  });

  if (reduceMotion || !('IntersectionObserver' in window)) {
    revealEls.forEach(function (el) { el.classList.add('is-visible'); });
  } else {
    var observer = new IntersectionObserver(function (entries) {
      entries.forEach(function (entry) {
        if (entry.isIntersecting) {
          entry.target.classList.add('is-visible');
          observer.unobserve(entry.target);
        }
      });
    }, { rootMargin: '0px 0px -8% 0px', threshold: 0.12 });
    revealEls.forEach(function (el) { observer.observe(el); });
  }

  // ---------- Footer year ----------
  var year = document.querySelector('[data-year]');
  if (year) year.textContent = String(new Date().getFullYear());

  // ---------- Lead form: progressive enhancement over a normal POST ----------
  var form = document.querySelector('.lead-form');
  if (!form || !window.fetch) return;

  var status = form.querySelector('.form-status');
  var submit = form.querySelector('button[type="submit"]');

  var showStatus = function (text, ok) {
    status.textContent = text;
    status.classList.toggle('is-ok', ok);
    status.classList.toggle('is-error', !ok);
  };

  form.addEventListener('submit', function (e) {
    e.preventDefault();

    var required = form.querySelectorAll('[required]');
    var firstInvalid = null;
    required.forEach(function (el) {
      var valid = el.type === 'checkbox' ? el.checked : el.value.trim() !== '';
      el.setAttribute('aria-invalid', valid ? 'false' : 'true');
      if (!valid && !firstInvalid) firstInvalid = el;
    });
    if (firstInvalid) {
      showStatus('Please fill in your name, a phone or email, and tick the consent box.', false);
      firstInvalid.focus();
      return;
    }

    submit.disabled = true;
    showStatus('Sending…', true);

    fetch(form.action, {
      method: 'POST',
      body: new FormData(form),
      headers: { 'Accept': 'application/json' }
    })
      .then(function (res) {
        return res.json().then(function (data) { return { ok: res.ok, data: data }; });
      })
      .then(function (r) {
        if (r.ok && r.data.ok) {
          form.reset();
          showStatus('Thank you! We have your application and will be in touch.', true);
        } else {
          showStatus(r.data.error || 'Something went wrong. Please try again.', false);
        }
      })
      .catch(function () {
        showStatus('Could not send the form. Please check your connection and try again.', false);
      })
      .then(function () {
        submit.disabled = false;
      });
  });
})();
