try:
    exec(open("/usr/_main.py").read(), {"__name__": "__main__"})
except Exception as e:
    import sys
    sys.print_exception(e)
