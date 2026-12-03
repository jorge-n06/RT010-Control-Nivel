classdef gestorMamdani < handle
    properties
        fis = []
        nombreArchivo = 'Ninguno'
    end
    methods
        function [ok, msg] = importarFIS(obj, ruta)
            try
                f = readfis(ruta);
                if ~isa(f, 'mamfis')
                    ok = false; msg = 'Debe ser un controlador tipo Mamdani.'; return;
                end
                if numel(f.Inputs) ~= 2 || numel(f.Outputs) ~= 1
                    ok = false; msg = 'Se requieren 2 entradas (Error, dError) y 1 salida.'; return;
                end
                obj.fis = f;
                [~, n, e] = fileparts(ruta);
                obj.nombreArchivo = [n, e];
                ok = true; msg = ['Cargado: ', obj.nombreArchivo];
            catch ME
                ok = false; msg = ME.message;
            end
        end
        function exportarFIS(obj, rutaDestino)
            if ~isempty(obj.fis)
                writeFIS(obj.fis, rutaDestino);
            end
        end
    end
end
