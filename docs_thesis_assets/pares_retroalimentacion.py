# -*- coding: utf-8 -*-
"""
Efecto de la re-planificacion con retroalimentacion: comparacion pareada CON/SIN (Wilcoxon) a partir de
explainability/data/combo.csv (generado por `python run_xai.py sim-table`). Cada fila es un par exacto del manifiesto:
mismo plan inicial, mismo evento y mismo replanificador.

    python docs_thesis_assets/pares_retroalimentacion.py
    -> explainability/out/pares_retroalimentacion_wilcoxon.txt (y lo imprime)
"""
import os
import sys

import pandas as pd
from scipy.stats import wilcoxon

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
COMBO = os.path.join(REPO, "explainability", "data", "combo.csv")
OUT = os.path.join(REPO, "explainability", "out", "pares_retroalimentacion_wilcoxon.txt")


def line(df, name):
    if len(df) < 2:
        return f"{name:28s} n={len(df):2d} | (muy pocos pares para Wilcoxon)"
    try:
        p = wilcoxon(df.distance_no_feedback, df.distance_with_feedback).pvalue
        p = f"{p:.4g}"
    except ValueError:
        p = "n/a"
    return (f"{name:28s} n={len(df):2d} | distancia: ganancia media {df.gain_distance_pct.mean():6.2f} % "
            f"(mediana {df.gain_distance_pct.median():6.2f} %), mejora en {(df.gain_distance_pct > 0).sum()}/{len(df)}, "
            f"Wilcoxon p={p} | retraso: ganancia media {df.gain_time_pct.mean():7.2f} %, "
            f"mejora en {(df.gain_time_pct > 0).sum()}/{len(df)}")


def main():
    if not os.path.isfile(COMBO):
        sys.exit(f"No existe {COMBO}: ejecuta antes `python run_xai.py sim-table`.")
    c = pd.read_csv(COMBO)
    c["n_clientes"] = c["instance"].str.extract(r"_(\d+)c_")[0].astype(int)
    out = ["Efecto de la re-planificacion con retroalimentacion (pares exactos CON/SIN del manifiesto: "
           "mismo plan, evento y replanificador)",
           f"Fuente: explainability/data/combo.csv ({len(c)} pares; ganancia positiva = mejora con retroalimentacion)", ""]
    out.append(line(c, "Todos"))
    for col, label in (("replanner", "Replanificador"), ("event_kind", "Evento"), ("n_clientes", "Instancia (clientes)")):
        if col in c:
            for k, g in c.groupby(col):
                out.append(line(g, f"{label} {k}"))
    out += ["", "Detalle por par:"]
    cols = [x for x in ("instance", "algorithm", "event_kind", "replanner", "distance_no_feedback",
                        "distance_with_feedback", "gain_distance_pct", "gain_time_pct", "report_with", "report_no")
            if x in c]
    out.append(c[cols].to_string(index=False))
    text = "\n".join(out)
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w", encoding="utf-8") as f:
        f.write(text + "\n")
    print(text)
    print(f"\n-> {OUT}")


if __name__ == "__main__":
    main()
