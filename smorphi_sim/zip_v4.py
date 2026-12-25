import zipfile, glob, re
skip = re.compile(r"^(diag_|check_|make_|zip_)")
with zipfile.ZipFile("smorphi_sim_v4.zip", "w", zipfile.ZIP_DEFLATED) as z:
    for pat in ("*.py", "*.xml", "*.json"):
        for f in glob.glob(pat):
            if not skip.match(f):
                z.write(f, f)
    for f in glob.glob("configs/*.json"):
        z.write(f, f.replace("\\", "/"))
    z.write("results/chosen_params.json", "results/chosen_params.json")
print(zipfile.ZipFile("smorphi_sim_v4.zip").namelist())