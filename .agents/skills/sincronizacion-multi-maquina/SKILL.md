---
name: sincronizacion-multi-maquina
description: >-
  Protocolo obligatorio de sincronización y transferencia de contexto entre la Laptop, la PC de Escritorio (RTX 4070 Ti / Quartus / FPGA) y la NUC de Laboratorio mediante CONTEXTO_SESIONES.md. Usar al iniciar sesión tras git pull, al cerrar avances o discusiones relevantes para TT2.tex, y antes de cada git push.
---

# Sincronización Multi-Máquina (`CONTEXTO_SESIONES.md`)

Este repositorio se desarrolla alternando entre **Laptop**, **PC de Escritorio** (GPU RTX 4070 Ti / Quartus Prime Pro / DE25-Nano) y **Intel NUC de Laboratorio** (Franka Emika Panda). Para evitar pérdida de contexto, decisiones repetidas o hallazgos olvidados al redactar `TT2.tex`, sigue siempre este flujo:

## 1. Al iniciar sesión o tras hacer `git pull`
1. Lee [`CONTEXTO_SESIONES.md`](../../../CONTEXTO_SESIONES.md) completo (en especial las secciones **1. Snapshot del Estado Actual**, **2. Acuerdos para `TT2.tex`** y la última entrada de **4. Registro Cronológico de Sesiones**).
2. Si la tarea involucra resultados experimentales recientes, consulta también las últimas etapas de [`franka_fpga_ws/BITACORA_IMPLEMENTACION_TT2.md`](../../../franka_fpga_ws/BITACORA_IMPLEMENTACION_TT2.md).
3. Identifica en qué máquina estás trabajando (ej. presencia de GPU NVIDIA, Quartus instalado o acceso a `franka_fpga_ws/data/`) y retoma el "Siguiente paso sugerido" sin duplicar trabajo ya resuelto.

## 2. Durante y al cerrar la sesión (antes de `git commit && git push`)
1. Actualiza la **Sección 1 (Snapshot)** de `CONTEXTO_SESIONES.md` si cambió el estado de objetivos, archivos maestros o etapa activa.
2. Agrega cualquier acuerdo técnico, interpretación de resultados, limitación detectada o punto que el usuario quiera incluir en `TT2.tex` dentro de la **Sección 2 (Acuerdos, Discusiones y Puntos Obligatorios para Redactar en `TT2.tex`)**.
3. Añade una entrada concisa y estructurada en la **Sección 4 (Registro Cronológico de Sesiones)** indicando:
   - Fecha y máquina (`Laptop` / `PC de Escritorio` / `NUC Lab`).
   - Qué se completó y rutas exactas de artefactos clave.
   - Decisiones tomadas o bloqueos abiertos.
   - Siguiente paso claro para la otra máquina.
4. Verifica con `git status` que no se estén versionando archivos crudos pesados (`*.csv`, `*.npz`, `*.pkl` bajo `franka_fpga_ws/data/`).
5. Haz `commit` con la identidad del proyecto (`RamiroM16 <rmd161297@gmail.com>`) y `git push origin analyze_current_project`.

## 3. Al redactar `Documentacion/TT2/TT2.tex`
- Además de seguir `.agents/skills/redaccion-tt-upiita/SKILL.md`, revisa obligatoriamente cada subsección de la **Sección 2** de `CONTEXTO_SESIONES.md` como checklist de contenido para garantizar que todas las discusiones técnicas acordadas con el usuario queden reflejadas formalmente en el documento.
