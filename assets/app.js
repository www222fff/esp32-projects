(function () {
  var state = { difficulty: "all", category: "all" };
  var cards = Array.prototype.slice.call(document.querySelectorAll(".card"));
  var count = document.getElementById("count");
  var empty = document.getElementById("empty");
  var buttons = Array.prototype.slice.call(document.querySelectorAll(".chip-btn"));

  function apply() {
    var shown = 0;
    cards.forEach(function (card) {
      var okDiff = state.difficulty === "all" || card.getAttribute("data-difficulty") === state.difficulty;
      var okCat = state.category === "all" || card.getAttribute("data-category") === state.category;
      var show = okDiff && okCat;
      card.hidden = !show;
      if (show) shown += 1;
    });
    count.textContent = "显示 " + shown + " 个项目";
    empty.hidden = shown !== 0;
  }

  buttons.forEach(function (btn) {
    btn.addEventListener("click", function () {
      var filter = btn.getAttribute("data-filter");
      var value = btn.getAttribute("data-value");
      state[filter] = value;
      buttons.forEach(function (other) {
        if (other.getAttribute("data-filter") === filter) {
          other.classList.toggle("is-on", other === btn);
          other.setAttribute("aria-pressed", other === btn ? "true" : "false");
        }
      });
      apply();
    });
    btn.setAttribute("aria-pressed", btn.classList.contains("is-on") ? "true" : "false");
  });
})();
