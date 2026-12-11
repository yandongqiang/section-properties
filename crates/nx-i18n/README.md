# nx-i18n

UI language switch (中文 / English) for the Civil NX replication.

* `set_lang` / `lang` / `is_zh`: a process-wide language setting. There is one UI per process.
* `tr(en)`: looks up the Chinese table using the exact English text as the key. If the key is missing, the English text is returned.
* `trf!(en_fmt, zh_fmt, args…)`: a bilingual `format!`. The compiler checks both templates.
* Feature `egui`: `Tr` impls for egui text types. Only the GUI enables it, so the model crates build without egui.

Numbers never depend on the language. Project files contain no language-dependent data.
