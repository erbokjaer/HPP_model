function registerInProject(file)
    % add a newly generated model to the MATLAB project (no-op if already in it)
    % (a model generated outside the project folder, e.g. a test build of
    % a template, is not added)
    pr = currentProject;
    if ~startsWith(string(file), string(pr.RootFolder)), return, end
    if isempty(findFile(pr, file))
        addFile(pr, file);
    end
end
