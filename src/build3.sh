{ cat head3.html body3.html; echo "<script src=\"$1\"></script>"; echo "<script>"; grep -v "module.exports" kin.js; cat i18n.js i18n_dict.js i18n_io.js app3.js; echo "</script></body></html>"; }
